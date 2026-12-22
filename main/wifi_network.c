/*
 * This file is part of the WiCAN project.
 *
 * Copyright (C) 2022  Meatpi Electronics.
 * Written by Ali Slim <ali@meatpi.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <lwip/sockets.h>

#include "esp_log_wican.h"
#include "config_server.h"
#include "comm_server.h"
#include "wican_settings.h"
#include "types.h"

#define TAG  __func__

static esp_netif_t* ap_netif = NULL;
static esp_netif_t* sta_netif = NULL;
static esp_event_handler_instance_t instance_any_id = NULL;
static esp_event_handler_instance_t instance_got_ip = NULL;


static int s_retry_num = 0;
static EventGroupHandle_t s_wifi_event_group = NULL;
#define WIFI_CONNECTED_BIT          BIT0  // indicates that STA is connected and has an IP
#define WIFI_DISCONNECTED_BIT       BIT2
#define WIFI_INIT_BIT               BIT3  // indicates that WiFi is started
#define WIFI_CONNECT_IDLE_BIT       BIT4  // indicates that STA can try to connect in case WIFI_DISCONNECTED_BIT is set

static TaskHandle_t xwifi_handle = NULL;

static void wifi_network_event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
    	ESP_LOGI(TAG, "WIFI_EVENT_STA_START");
        // esp_wifi_connect(); // Done in wifi_conn_task()
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
    	ESP_LOGI(TAG, "WIFI_EVENT_STA_DISCONNECTED");

    	xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    	xEventGroupSetBits(s_wifi_event_group, WIFI_DISCONNECTED_BIT | WIFI_CONNECT_IDLE_BIT);
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
    	ESP_LOGI(TAG, "IP_EVENT_STA_GOT_IP");
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));

        char sta_ip[20] = {0};
        snprintf(sta_ip, sizeof(sta_ip), IPSTR, IP2STR(&event->ip_info.ip));
        config_server_set_sta_ip(sta_ip);

        s_retry_num = 0;
        xEventGroupClearBits(s_wifi_event_group, WIFI_DISCONNECTED_BIT);
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_CONNECT_IDLE_BIT);
    }

    if (event_base != WIFI_EVENT) {
        return;
    }
    if (event_id == WIFI_EVENT_AP_STACONNECTED)
    {
        ESP_LOGI(TAG, "WIFI_EVENT_AP_STACONNECTED, station "MACSTR" join, AID=%d",
                 MAC2STR(((wifi_event_ap_staconnected_t*) event_data)->mac), ((wifi_event_ap_staconnected_t*) event_data)->aid);
    }
    else if (event_id == WIFI_EVENT_AP_STADISCONNECTED)
    {
        const wifi_event_ap_stadisconnected_t *event = event_data;
        tcp_ap_station_disconnected(event->mac);
        ESP_LOGI(TAG, "WIFI_EVENT_AP_STADISCONNECTED, station "MACSTR" leave, AID=%d",
                 MAC2STR(event->mac), event->aid);
    }
    else if(event_id == WIFI_EVENT_AP_START)
    {
    	ESP_LOGI(TAG, "WIFI_EVENT_AP_START");
    }
}

void wifi_network_stop()
{
	xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);

	if (xEventGroupGetBits(s_wifi_event_group) & WIFI_INIT_BIT) {
		// Disconnect STA
		if ((settings_get_int(CFG_WIC_HSI) & WIC_HSI_WEB) == WIC_HSI_WEB) {
			esp_err_t ret = esp_wifi_disconnect();
			if (ret != ESP_OK && ret != ESP_ERR_WIFI_NOT_STARTED) {
				ESP_LOGE(TAG, "esp_wifi_disconnect failed: %s", esp_err_to_name(ret));
			}
		}

		// Stop WiFi, impact all modes (AP/STA/APSTA)
		esp_err_t ret = esp_wifi_stop();
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_wifi_stop failed: %s", esp_err_to_name(ret));
		}

		ESP_LOGW(TAG, "WiFi stopped");
	}
	xEventGroupClearBits(s_wifi_event_group, WIFI_INIT_BIT);

	if (instance_got_ip != NULL) {
		esp_err_t ret = esp_event_handler_instance_unregister(IP_EVENT,
				IP_EVENT_STA_GOT_IP,
				instance_got_ip);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_event_handler_instance_unregister(IP) failed: %s", esp_err_to_name(ret));
		}
	
		instance_got_ip = NULL;
	}

	if (instance_any_id != NULL) {
		esp_err_t ret = esp_event_handler_instance_unregister(WIFI_EVENT,
				ESP_EVENT_ANY_ID,
				instance_any_id);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_event_handler_instance_unregister(WIFI) failed: %s", esp_err_to_name(ret));
		}

		instance_any_id = NULL;
	}
}

void wifi_network_start()
{
	if (xEventGroupGetBits(s_wifi_event_group) & WIFI_INIT_BIT) {
		return;
	}

    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);

	if (instance_any_id == NULL) {
		esp_err_t ret = esp_event_handler_instance_register(WIFI_EVENT,
				ESP_EVENT_ANY_ID,
				&wifi_network_event_handler,
				NULL,
				&instance_any_id);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_event_handler_instance_register(WIFI) failed: %s", esp_err_to_name(ret));
		}
	}

	if (instance_got_ip == NULL) {
		esp_err_t ret = esp_event_handler_instance_register(IP_EVENT,
				IP_EVENT_STA_GOT_IP,
				&wifi_network_event_handler,
				NULL,
				&instance_got_ip);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_event_handler_instance_register(IP) failed: %s", esp_err_to_name(ret));
		}
	}

	// Start WiFi, impact all modes (AP/STA/APSTA)
	esp_err_t ret = esp_wifi_start();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_wifi_start failed: %s", esp_err_to_name(ret));
	} else {
	    ESP_LOGW(TAG, "WiFi started");

		xEventGroupSetBits(s_wifi_event_group, WIFI_INIT_BIT | WIFI_DISCONNECTED_BIT | WIFI_CONNECT_IDLE_BIT);
	}
}

bool wifi_network_is_connected()
{
	if (s_wifi_event_group != NULL) {
		return (xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT) == WIFI_CONNECTED_BIT;
	}
	return false;
}

static void wifi_conn_task(void *pvParameters)
{
	static const TickType_t connect_delay_ms[] = {1000, 1000, 2000, 2000, 3000, 3000};

	while(1)
	{
		xEventGroupWaitBits(s_wifi_event_group,
					WIFI_INIT_BIT | WIFI_DISCONNECTED_BIT,
					pdFALSE,
					pdTRUE,
					portMAX_DELAY);
		ESP_LOGI(TAG, "Trying to connect...");
		xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECT_IDLE_BIT);

		// Impacts STA and APSTA modes only
        esp_err_t ret = esp_wifi_connect();
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(ret));
		} else {
			xEventGroupWaitBits(s_wifi_event_group,
					WIFI_CONNECT_IDLE_BIT,
					pdFALSE,
					pdTRUE,
					portMAX_DELAY);
		}

		vTaskDelay(pdMS_TO_TICKS(connect_delay_ms[s_retry_num++]));
		s_retry_num %= (sizeof(connect_delay_ms)/sizeof(TickType_t));
	}
}

void wifi_network_init()
{
	if (s_wifi_event_group == NULL) {
		s_wifi_event_group = xEventGroupCreate();

		ap_netif = esp_netif_create_default_wifi_ap();
		sta_netif = esp_netif_create_default_wifi_sta();
	}

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t ret = esp_wifi_init(&cfg);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(ret));
	}

    ret = esp_wifi_set_storage(WIFI_STORAGE_RAM);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_wifi_set_storage failed: %s", esp_err_to_name(ret));
	}

	const uint32_t wic_hsi = settings_get_int(CFG_WIC_HSI);
    if((wic_hsi & WIC_HSI_WEB) == WIC_HSI_WEB)
    {
        wifi_config_t wifi_config_sta = {
            .sta = {
                .ssid = "",
                .password = "",
                /* Setting a password implies station will connect to all security modes including WEP/WPA.
                * However these modes are deprecated and not advisable to be used. Incase your Access point
                * doesn't support WPA2, these mode can be enabled by commenting below line */
                .threshold.authmode = WIFI_AUTH_WPA2_PSK,
                .rm_enabled = 1,
                .btm_enabled = 1,
                .scan_method = WIFI_ALL_CHANNEL_SCAN,
                .sort_method = WIFI_CONNECT_AP_BY_SIGNAL,
                .bssid_set = false,

                .pmf_cfg = {
                    .capable = true,
                    .required = false
                },
            },
        };

		settings_get_string(CFG_WIFI_STA_SSID, (char*)wifi_config_sta.sta.ssid, sizeof(wifi_config_sta.sta.ssid));
		settings_get_string(CFG_WIFI_STA_PASS, (char*)wifi_config_sta.sta.password, sizeof(wifi_config_sta.sta.password));

		if (wifi_config_sta.sta.ssid[0] == 0 || wifi_config_sta.sta.password[0] == 0) {
			// "WiCANabitabit"
			static const uint8_t rand1[13] = { 0xA3, 0x7F, 0x21, 0xDE, 0x9C, 0x44, 0xB8, 0x06, 0xE5, 0x37, 0xF1, 0x5A, 0xC2 };
			memcpy(wifi_config_sta.sta.ssid, rand1, sizeof(rand1));
			const uint8_t key1[13]  = { 0xF4, 0x16, 0x62, 0x9F, 0xD2, 0x25, 0xDA, 0x6F, 0x91, 0x56, 0x93, 0x33, 0xB6 };
			for (size_t i = 0; i < sizeof(key1); i++) {
				wifi_config_sta.sta.ssid[i] ^= key1[i];
			}

			// "airabit123"
			static const uint8_t rand2[10] = { 0x4D, 0x8E, 0x1B, 0xF3, 0x67, 0xA2, 0x09, 0xC4, 0x55, 0xE8 };
			memcpy(wifi_config_sta.sta.password, rand2, sizeof(rand2));
			const uint8_t key2[10] = { 0x2C, 0xE7, 0x69, 0x92, 0x05, 0xCB, 0x7D, 0xF5, 0x67, 0xDB };
			for (size_t i = 0; i < sizeof(key2); i++) {
				wifi_config_sta.sta.password[i] ^= key2[i];
			}
		}

		ESP_LOGW(TAG, "WEB ssid: %s", (char*)wifi_config_sta.sta.ssid);
		//ESP_LOGW(TAG, "WEB pass: %s", (char*)wifi_config_sta.sta.password);

		ret = esp_wifi_set_mode((wic_hsi & WIC_HSI_WIFI) == WIC_HSI_WIFI ? WIFI_MODE_APSTA : WIFI_MODE_STA);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_wifi_set_mode failed: %s", esp_err_to_name(ret));
		}
		ret = esp_wifi_set_config(WIFI_IF_STA, &wifi_config_sta);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_wifi_set_config failed: %s", esp_err_to_name(ret));
		}

		if(xwifi_handle == NULL) {
    		xTaskCreate(wifi_conn_task, "wifi_conn_task", 1024*2, NULL, 5, &xwifi_handle);
		}
	}

    if ((wic_hsi & WIC_HSI_WIFI) == WIC_HSI_WIFI)
    {
        const int8_t channel = settings_get_int(CFG_WIFI_AP_CH);
        ESP_LOGI(TAG, "AP Channel: %d", channel);

        wifi_config_t wifi_config_ap = {
            .ap = {
                .max_connection = 4,
                .authmode = WIFI_AUTH_WPA_WPA2_PSK
            },
        };
        wifi_config_ap.ap.channel = channel;

        fill_adapter_name((char *)wifi_config_ap.ap.ssid, sizeof(wifi_config_ap.ap.ssid));
		ESP_ERROR_CHECK(settings_get_string(CFG_WIFI_AP_PASS, (char*)wifi_config_ap.ap.password, sizeof(wifi_config_ap.ap.password)));
		const uint32_t passKey = generate_passkey(strtoul((char*)wifi_config_ap.ap.password, NULL, 10));
		snprintf((char*)wifi_config_ap.ap.password, sizeof(wifi_config_ap.ap.password), "%" PRIu32, passKey);

		ESP_LOGW(TAG, "WiFi ssid: %s", (char*)wifi_config_ap.ap.ssid);
		//ESP_LOGW(TAG, "WiFi pass: %s", (char*)wifi_config_ap.ap.password);

    	ret = esp_wifi_set_mode((wic_hsi & WIC_HSI_WEB) == WIC_HSI_WEB ? WIFI_MODE_APSTA : WIFI_MODE_AP);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_wifi_set_mode failed: %s", esp_err_to_name(ret));
		}
        ret = esp_wifi_set_config(WIFI_IF_AP, &wifi_config_ap);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_wifi_set_config failed: %s", esp_err_to_name(ret));
		}
        ret = esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_wifi_set_bandwidth failed: %s", esp_err_to_name(ret));
		}

        esp_netif_ip_info_t ipInfo = {
			.netmask = {
				.addr = ipaddr_addr("255.255.255.0"),
			},
		};
		if (settings_get_string(CFG_WIFI_AP_IP, (char*)wifi_config_ap.ap.password, sizeof(wifi_config_ap.ap.password)) == ESP_OK) {
			ipInfo.ip.addr = ipaddr_addr((const char*)wifi_config_ap.ap.password);
			ipInfo.gw.addr = ipaddr_addr((const char*)wifi_config_ap.ap.password);
		}
        
		ret = esp_netif_dhcps_stop(ap_netif);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_netif_dhcps_stop failed: %s", esp_err_to_name(ret));
		}
        ret = esp_netif_set_ip_info(ap_netif, &ipInfo);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_netif_set_ip_info failed: %s", esp_err_to_name(ret));
		}
        ret = esp_netif_dhcps_start(ap_netif);
		if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_netif_dhcps_start failed: %s", esp_err_to_name(ret));
		}
    }

	ESP_LOGW(TAG, "WiFi initialized");

	wifi_network_start();

	ret = esp_wifi_set_ps((wic_hsi & WIC_HSI_BLE) == WIC_HSI_BLE ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_wifi_set_ps failed: %s", esp_err_to_name(ret));
	} else {
		ESP_LOGW(TAG, "esp_wifi_set_ps set to : %s", ((wic_hsi & WIC_HSI_BLE) == WIC_HSI_BLE ? "MIN_MODEM" : "NONE"));
	}
}
