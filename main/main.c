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
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <driver/twai.h>
#include <driver/ledc.h>
#include <esp_mac.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <mbedtls/sha256.h>

#include <stdatomic.h>
#include <ctype.h> // isprint

#include "ver.h"
#include "types.h"
#include "comm_server.h"
#include "config_server.h"
#include "wican_settings.h"
#include "wican_commands.h"
#include "realdash.h"
#include "slcan.h"
#include "can.h"
#include "ble.h"
#include "wifi_network.h"
#include "gvret.h"
#include "sleep_mode.h"
#include "wc_uart.h"
#include "elm327.h"
#include "mqtt.h"
#include "ftp.h"

#include "esp_log_wican.h"
#include "gps_common.h"
#include "gps_nmea.h"

#define TAG  __func__

#define PRGEN_GPIO_NUM         2  // (Выход/nPRG_EN)  Установка '0' включает сигнал программирования PRG (~ +5В). Установка '1' выключает сигнал PRG (состояние по-умолчанию).
#define WIC_TX_LED_GPIO_NUM    7  // (Выход/BLUE)  Установка '1' включает светодиод VD7 зеленого цвета. Установка '0' - выключает светодиод.
#define CAN_TRES_GPIO_NUM      8  // (Выход/CAN_TRES)  Установка '0' подключает терминальный резистор CAN. Установка '1' отключает терминальный резистор CAN (состояние по-умолчанию).
#define WIC_RX_LED_GPIO_NUM    9  // (Выход/nBOOT_ESP)  Установка '0' включает светодиод VD8 зеленого цвета. Установка '1' - выключает светодиод.
#define GPS_POWER_GPIO_NUM     10 // (Выход/EN_VGPS)  Установка '1' включает питание приемника GPS (~ +3,3В). Установка '0' выключает питание GPS (состояние по-умолчанию).
#define WIC_POWER_LED_GPIO_NUM 19 // (Выход/LPWR)  Установка '1' включает светодиод VD10 зеленого цвета. Установка '0' - выключает светодиод.


#define GPIO_OUTPUT_PIN_SEL    ( (1ULL<<CAN_TRES_GPIO_NUM) | (1ULL<<WIC_TX_LED_GPIO_NUM) | (1ULL<<CAN_STDBY_GPIO_NUM) | (1ULL<<GPS_POWER_GPIO_NUM) | (1ULL<<PRGEN_GPIO_NUM) )
#define GPIO_OUTPUT_OD_PIN_SEL ( (1ULL<<WIC_RX_LED_GPIO_NUM) | (1ULL<<WIC_POWER_LED_GPIO_NUM) )

static QueueHandle_t xMsg_Tx_Queue, xmsg_ws_tx_queue, xmsg_ble_tx_queue, xmsg_uart_tx_queue, xmsg_kline_tx_queue;
static QueueHandle_t xMsg_Rx_Queue, xmsg_mqtt_rx_queue, xmsg_kline_rx_queue;
static QueueHandle_t eventTx_Queue = NULL; // one-sized queue to post 'host_txQueue' changes event
static uint32_t s_wic_hsi = 0;

static _Atomic(QueueHandle_t*) host_txQueue = NULL;
static atomic_uint host_tx_last_tick; // last time we successfully scheduled send message to host
static int64_t host_rx_last_time = 0; // last time we successfully received message from host (or fake-received when bulk-mode)
static const TickType_t RESPONSE_TICKS = pdMS_TO_TICKS(20);

static uint8_t protocol = SLCAN;

uint8_t project_hardware_rev;
int FTP_TASK_FINISH_BIT = BIT2;
EventGroupHandle_t xEventTask;
static uint8_t mqtt_elm327_log_en = 0;

static void log_can_to_mqtt(twai_message_t *frame, uint8_t type)
{
	static mqtt_can_message_t mqtt_msg;

	mqtt_msg.frame.extd = frame->extd;
	mqtt_msg.frame.rtr = frame->rtr;
	mqtt_msg.frame.ss = frame->ss;
	mqtt_msg.frame.self = frame->self;
	mqtt_msg.frame.dlc_non_comp = frame->dlc_non_comp;
	mqtt_msg.frame.identifier = frame->identifier;
	mqtt_msg.frame.data_length_code = frame->data_length_code;

	mqtt_msg.frame.data[0] = frame->data[0];
	mqtt_msg.frame.data[1] = frame->data[1];
	mqtt_msg.frame.data[2] = frame->data[2];
	mqtt_msg.frame.data[3] = frame->data[3];
	mqtt_msg.frame.data[4] = frame->data[4];
	mqtt_msg.frame.data[5] = frame->data[5];
	mqtt_msg.frame.data[6] = frame->data[6];
	mqtt_msg.frame.data[7] = frame->data[7];

	mqtt_msg.type = type;
	xQueueSend( xmsg_mqtt_rx_queue, &mqtt_msg, RESPONSE_TICKS );
}

static void elm327_log_can(twai_message_t *frame, uint8_t type)
{
#ifndef NDEBUG
	char buff[40];
	int offset = elm327_print_canid(buff, frame);

	for (int i = 0; i < TWAI_FRAME_MAX_DLC && i < frame->data_length_code; i++) {
		offset += sprintf(buff + offset, " %02X", frame->data[i]);
	}

	const char* tag = (type == ELM327_CAN_TX ? "can_tx_task" : "can_rx_task");
	ESP_LOGI(tag, "%s", buff);
#endif
}

static void set_wic_rx_led(const bool state)
{
	static bool current_state = false; // WiCAN RX led 'off' on start
	static int64_t next_check = 0;

	if (next_check > esp_timer_get_time()) {
		return;
	}
	if (current_state == state) {
		return;
	}

	current_state = state;
	gpio_set_level(WIC_RX_LED_GPIO_NUM, current_state ? 0 : 1);
	next_check = esp_timer_get_time() +  20*1000;
}

static void set_wic_tx_led(const bool state)
{
	static bool current_state = false; // WiCAN TX led 'off' on start
	static int64_t next_check = 0;

	if (next_check > esp_timer_get_time()) {
		return;
	}
	if (current_state == state) {
		return;
	}

	current_state = state;
	gpio_set_level(WIC_TX_LED_GPIO_NUM, current_state ? 1 : 0);
	next_check = esp_timer_get_time() +  20*1000;
}

static bool hasHostTxConnection()
{
	return esp_timer_get_time() - host_rx_last_time < 6000*1000; // doubled PING time
}

static StaticSemaphore_t tx_lock_storage;
static SemaphoreHandle_t tx_lock;
static atomic_uint tx_generation;

// All producers use this lock. Consumers only free slots and never take it.
bool tx_enqueue_message(QueueHandle_t queue, const char *data, size_t length, uint32_t timeout_ms)
{
	if (!queue || !data) {
		return false;
	}
	if (!length) {
		return true;
	}

	xdev_tx_buffer item;
	const size_t slots = 1 + (length - 1) / sizeof(item.ucElement);
	const unsigned generation = atomic_load(&tx_generation);
	const TickType_t start = xTaskGetTickCount();
	const TickType_t limit = pdMS_TO_TICKS(timeout_ms);
	TickType_t remaining = limit;

	while (xSemaphoreTake(tx_lock, remaining) == pdTRUE) {
		if (generation != atomic_load(&tx_generation)) {
			xSemaphoreGive(tx_lock);
			return false;
		}

		// Reserve the entire message before exposing its first fragment.
		// A single fragment can use the queue's own capacity check.
		if (slots == 1 || uxQueueSpacesAvailable(queue) >= slots) {
			size_t offset = 0;
			while (offset < length) {
				item.usLen = MIN(length - offset, sizeof(item.ucElement));
				memcpy(item.ucElement, data + offset, item.usLen);
				if (xQueueSend(queue, &item, 0) != pdTRUE) {
					configASSERT(offset == 0);
					break;
				}
				offset += item.usLen;
			}
			if (offset == length) {
				xSemaphoreGive(tx_lock);
				return true;
			}
		}
		xSemaphoreGive(tx_lock);

		// Do not block disconnects or unrelated queues while waiting for space.
		if (xTaskGetTickCount() - start >= limit) {
			break;
		}
		vTaskDelay(1);
		const TickType_t elapsed = xTaskGetTickCount() - start;
		remaining = elapsed < limit ? limit - elapsed : 0;
	}
	return false;
}

bool host_tx_task(const char* str, uint32_t len, QueueHandle_t *q)
{
	if (!str || !q || !*q || !hasHostTxConnection()) {
		return false;
	}

	const size_t length = len ? len : strlen(str);
	if (!tx_enqueue_message(*q, str, length, 100)) {
		ESP_LOGE(TAG, "TX enqueue failed: len=%u, free=%u",
				(unsigned)length, (unsigned)uxQueueSpacesAvailable(*q));
		return false;
	}
	atomic_store(&host_tx_last_tick, xTaskGetTickCount());
	return true;
}

static QueueHandle_t* getHostTxQueue()
{
	return atomic_load(&host_txQueue);
}

static int hostHasNewData()
{
	return uxQueueMessagesWaiting(xMsg_Rx_Queue)
		|| getHostTxQueue() == NULL; // terminates waiting in case no connection to host
}

static bool setHostTxQueue(QueueHandle_t* const queue)
{
	QueueHandle_t* const txQueue = getHostTxQueue();
	if (txQueue == queue) {
		return true;
	}

	if (queue != NULL && txQueue != NULL) {
		ESP_LOGE(TAG, "simultaneous session");
		host_tx_task("simultaneous_session_UNABLETOCONNECT\r>", 0, queue);
		return false;
	}

	QueueHandle_t* const old_txQueue = atomic_exchange(&host_txQueue, queue);
	dev_channel_t event = DEV_NONE;

	if (queue == NULL) {
		if (old_txQueue == NULL) { // someone was faster than we do
			return true;
		}
		ESP_LOGW(TAG, "to NULL");
		xSemaphoreTake(tx_lock, portMAX_DELAY);
		atomic_fetch_add(&tx_generation, 1);
		xQueueReset(*old_txQueue);
		xSemaphoreGive(tx_lock);
	}
	 else if (queue == &xmsg_uart_tx_queue) {
		ESP_LOGW(TAG, "to USB");
		event = DEV_UART;
	}
	 else if (queue == &xmsg_ble_tx_queue) {
		ESP_LOGW(TAG, "to BLE");
		event = DEV_BLE;
	}
	 else if (queue == &xMsg_Tx_Queue) {
		ESP_LOGW(TAG, "to WIFI");
		event = DEV_WIFI;
	}
	else if (queue == &xmsg_ws_tx_queue) {
		ESP_LOGW(TAG, "to WEB");
		event = DEV_WIFI_WS;
	}
	else {
		ESP_LOGW(TAG, "to <unk>");
	}

	xQueueOverwrite(eventTx_Queue, &event);

	return true;
}

static void host_rx_task(void *pvParameters)
{
	xdev_buffer rx_buffer = {0};
	host_rx_last_time = esp_timer_get_time();

	while(true)
	{
		const uint8_t perm_delay = (protocol == OBD_ELM327 ? elm327_perm_delay() : 0);

		/**
		 * modes:
		 * - normal (recv-send)
		 * - perm_commands (send), ping_3s (for recv)
		 * - monitor (send), ping_3s (for recv)
		 * - bulk (recv), idle_cmd (for missed recv)
		 */
		if (xQueueReceive(xMsg_Rx_Queue, &rx_buffer, pdMS_TO_TICKS(perm_delay > 0 ? perm_delay : 15)) != pdTRUE) {
			if (!hasHostTxConnection()) { // no 'ping' for over 3s*2 (looks like AKM was terminated)
				if (getHostTxQueue()) {
					notify_connection_closed(DEV_NONE);
					wican_commands_reset();
					// esp_restart();
				}

				host_rx_last_time = esp_timer_get_time(); // prevents spamming
			}

			bool hasCommand = false;
			if (getHostTxQueue()) {
				if (perm_delay > 0) {
					hasCommand = elm327_process_perm_cmd(&rx_buffer);
				} else if (esp_timer_get_time() - host_rx_last_time > 2000*1000) {
					if (elm327_process_idle_cmd(&rx_buffer)) { // send idle_cmd in case 'bulk' mode in on
						hasCommand = true;
						host_rx_last_time = esp_timer_get_time();
					}
				}
			}
			if (!hasCommand) {
				continue;
			}
		} else {
			host_rx_last_time = esp_timer_get_time();
		}

		// ESP_LOG_BUFFER_HEXDUMP(TAG, rx_buffer.ucElement, rx_buffer.usLen, ESP_LOG_INFO);

		uint8_t* msg_ptr = rx_buffer.ucElement;
		int temp_len = rx_buffer.usLen;

		QueueHandle_t* queue = NULL;
		if(rx_buffer.dev_channel == DEV_WIFI) {
			if (tcp_port_open()) {
				queue = &xMsg_Tx_Queue;
			}
		} else if(rx_buffer.dev_channel == DEV_BLE) {
			if (ble_connected()) {
				queue = &xmsg_ble_tx_queue;
			}
		} else if(rx_buffer.dev_channel == DEV_UART) {
			queue = &xmsg_uart_tx_queue;
		} else { // if(rx_buffer.dev_channel == DEV_WIFI_WS) {
			if (config_server_get_ws_status() == 1) {
				queue = &xmsg_ws_tx_queue;
			}
		}

		if (!queue) {
			continue;
		}
		if (!setHostTxQueue(queue)) {
			continue;
		}

		if(protocol == OBD_ELM327)
		{
			if (rx_buffer.dev_channel == DEV_WIFI_WS && config_server_ws_connected()) {
				twai_message_t tx_msg;
				slcan_parse_str(msg_ptr, temp_len, &tx_msg, queue);
			} else {
				elm327_process_cmd(msg_ptr, temp_len, queue, hostHasNewData);
			}
		}
		else if(protocol == SLCAN)
		{
			twai_message_t tx_msg;
			slcan_parse_str(msg_ptr, temp_len, &tx_msg, queue);
		}
		else if(protocol == REALDASH)
		{
			twai_message_t tx_msg;
			if(real_dash_parse_66(&tx_msg, msg_ptr) == 0) {
				real_dash_parse_44(&tx_msg, msg_ptr, temp_len);
			}

			tx_msg.self = 0;
			can_send(&tx_msg, portMAX_DELAY);
		}
		else if(protocol == SAVVYCAN)
		{
			twai_message_t tx_msg;
			gvret_parse(msg_ptr, temp_len, &tx_msg, queue);
		}
	}
}

static void can_rx_task(void *pvParameters)
{
	xdev_buffer ucTCP_TX_Buffer;
	twai_message_t rx_msg;
	mqtt_can_message_t mqtt_rx_msg;
	static int64_t can_disable_request_time = 0;

	while(true)
	{
		if(can_receive(&rx_msg, pdMS_TO_TICKS(5)) == ESP_OK)
		{
			// ESP_LOGI(TAG, "%08X%c  %02X %02X %02X %02X %02X %02X %02X %02X",
			// 	(unsigned int)(rx_msg.identifier&TWAI_EXTD_ID_MASK), (rx_msg.extd ? 'x' : ' '),
			// 	(unsigned int)rx_msg.data[0], (unsigned int)rx_msg.data[1], (unsigned int)rx_msg.data[2],
			// 	(unsigned int)rx_msg.data[3], (unsigned int)rx_msg.data[4], (unsigned int)rx_msg.data[5],
			// 	(unsigned int)rx_msg.data[6], (unsigned int)rx_msg.data[7]);

			ucTCP_TX_Buffer.ucElement[0] = 0;
			ucTCP_TX_Buffer.usLen = 0;

			if (protocol == OBD_ELM327) {
				// if (txQueue == &xmsg_ws_tx_queue && config_server_ws_connected()) {
				// 	ucTCP_TX_Buffer.usLen = slcan_parse_frame(ucTCP_TX_Buffer.ucElement, &rx_msg);
				// } else {
					ucTCP_TX_Buffer.usLen = elm327_process_can_frame(ucTCP_TX_Buffer.ucElement, sizeof(ucTCP_TX_Buffer.ucElement), &rx_msg);
				// }
			}
			else if (protocol == SLCAN) {
				ucTCP_TX_Buffer.usLen = slcan_parse_frame(ucTCP_TX_Buffer.ucElement, &rx_msg);
			}
			else if (protocol == REALDASH) {
				ucTCP_TX_Buffer.usLen = real_dash_set_66(&rx_msg, ucTCP_TX_Buffer.ucElement);
			}
			else if (protocol == SAVVYCAN) {
				ucTCP_TX_Buffer.usLen = gvret_parse_can_frame(ucTCP_TX_Buffer.ucElement, &rx_msg);
			}

			QueueHandle_t* const txQueue = getHostTxQueue();
			if (txQueue) {
				if (ucTCP_TX_Buffer.usLen > 0) {
					host_tx_task((const char*)ucTCP_TX_Buffer.ucElement, ucTCP_TX_Buffer.usLen, txQueue);
				}
				can_disable_request_time = 0;
			} else { // no activity on WiCAN
				if (can_disable_request_time == 0) {
					can_disable_request_time = esp_timer_get_time();
				} else if (esp_timer_get_time() - can_disable_request_time > 6000*1000) { // doubled PING time before actual CAN disabling
					can_disable();
					gpio_set_level(CAN_TRES_GPIO_NUM, 1); // CAN TR 'off'
				}
			}

			if(mqtt_connected() && mqtt_elm327_log_en == 0)
			{
				mqtt_rx_msg.frame.extd = rx_msg.extd;
				mqtt_rx_msg.frame.rtr = rx_msg.rtr;
				mqtt_rx_msg.frame.ss = rx_msg.ss;
				mqtt_rx_msg.frame.self = rx_msg.self;
				mqtt_rx_msg.frame.dlc_non_comp = rx_msg.dlc_non_comp;
				mqtt_rx_msg.frame.identifier = rx_msg.identifier;
				mqtt_rx_msg.frame.data_length_code = rx_msg.data_length_code;

				mqtt_rx_msg.frame.data[0] = rx_msg.data[0];
				mqtt_rx_msg.frame.data[1] = rx_msg.data[1];
				mqtt_rx_msg.frame.data[2] = rx_msg.data[2];
				mqtt_rx_msg.frame.data[3] = rx_msg.data[3];
				mqtt_rx_msg.frame.data[4] = rx_msg.data[4];
				mqtt_rx_msg.frame.data[5] = rx_msg.data[5];
				mqtt_rx_msg.frame.data[6] = rx_msg.data[6];
				mqtt_rx_msg.frame.data[7] = rx_msg.data[7];

				mqtt_rx_msg.type = MQTT_CAN;
				xQueueSend( xmsg_mqtt_rx_queue, &mqtt_rx_msg, RESPONSE_TICKS );
			}
		}
	}
}

static void nmea_rx_task(void *pvParameters)
{
	// commands (Trema GPS модуль ATGM336H):
	// $PCAS02,1000  // gps_select_updaterate(1) - УСТАНОВКА ЧАСТОТЫ ОБНОВЛЕНИЯ ДАННЫХ (1 раз в секунду)
	// $PCAS03,0,0,0,0,1,0,0,0,0,0,0,,0,0  // gps_select_composition(NMEA_RMC) - УСТАНОВКА СОСТАВА ПАКЕТА NMEA
	// $PCAS10,0  // gps_reset(0) (0 - HOT_START, 1 - WARM_START, 2 - COLD_START, 3 - FACTORY_SET)
	/*
	char gps_init_commands[] = "\
$PCAS02,1000\
$PCAS03,0,0,0,0,1,0,0,0,0,0,0,,0,0\
";
	*/

	// commands (GPS модуль GT-502GG):
	// $PMTK220,1000 - Position Fix Interval (Packet Type: 220 PMTK_SET_POS_FIX)
	// $PMTK314,1,1,1,1,1,5,0,0,0,0,0,0,0,0,0,0,0,1,0 -  totally 19 data fields that present output frequencies for the 19 supported NMEA sentences individually (Packet Type: 314 PMTK_API_SET_NMEA_OUTPUT)
	/*
	char gps_init_commands[] = "\
$PMTK220,1000\
$PMTK314,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0\
";
	*/

	static char gps_setting[LEN_GPS_INIT]; // can go to .bss since task runs forever

	int gps_baud = 9600;
	int gps_parity = 0;
	int gps_dataBits = 8;
	int gps_stopBits = 0;

	// load GPS COM settings (i.e. '9600_0_8_0')
	if (settings_get_string(CFG_GPS_SETT, gps_setting, sizeof(gps_setting)) == ESP_OK) {
		if (sscanf(gps_setting, "%d_%d_%d_%d", &gps_baud, &gps_parity, &gps_dataBits, &gps_stopBits) != 4) {
			ESP_LOGE(TAG, "Unexpected fields count in: %s", gps_setting);
		}
	}

	xdev_buffer waste_buffer;

	while(true)
	{
		vTaskDelay(pdMS_TO_TICKS(50));
		gps_wait_enabled(portMAX_DELAY);

		QueueHandle_t* const txQueue = getHostTxQueue();
		if (txQueue == NULL // no activity on WiCAN
			|| txQueue == &xmsg_uart_tx_queue // protects against simulteneous use of USB and GPS
			) {
			gps_set_enabled(false, false); // pause 'nmea_rx_task'
			wc_gps_update(false); // switch to USB
			continue;
		}

		if (elm327_process_idle_cmd(&waste_buffer)) { // be silent when 'bulk' mode in on
			continue;
		}

		if (!wc_gps_active()) {
			if (!wc_gps_set_baudrate(gps_baud, gps_parity, gps_dataBits, gps_stopBits)) {
				continue;
			}
			if (settings_get_string(CFG_GPS_INIT, gps_setting, sizeof(gps_setting)) == ESP_OK) {
				gps_nmea_send_commands(gps_setting, txQueue);
			}
		}

		wc_gps_update(true);
		gps_nmea_read_sentence(2000, /*gps_nmea_debug_process_sentence*/gps_nmea_process_sentence, getHostTxQueue, gps_is_debug());
	}
}

// Используем аппаратный ШИМ (LEDC) в ESP32-C3
#define TOTAL_STEPS    (80)

// Функция расчета ШИМ на основе кубического полинома (CIE 1931)
// @param step Текущий шаг от 0 до TOTAL_STEPS
// @return Значение duty cycle для 12-битного ШИМ (0-4095)
//
uint32_t calculate_log_duty(int step)
{
    // Приводим текущий шаг к нормализованному значению от 0.0 до 1.0
    const float normalized = (float)step / (float)TOTAL_STEPS;
    
    // Кубический полином: y = x^3 * 4095
    const float pwm_float = normalized * normalized * normalized * 4095.0f;
    
    // Округляем до ближайшего целого
	const uint32_t result = (uint32_t)(pwm_float + 0.5f);

    return result < 2 ? 2 : result; // WiCAN specific: не гасим в 0
}

static void ping_pong_task(void *pvParameters)
{
	static const int LED_GPIO = WIC_POWER_LED_GPIO_NUM; // GPIO пин светодиода
	static const int LEDC_MODE = LEDC_LOW_SPEED_MODE;
	static const int LEDC_CHANNEL = LEDC_CHANNEL_0;
	static const int LEDC_TIMER = LEDC_TIMER_0;
	static const int LEDC_RESOLUTION = LEDC_TIMER_12_BIT; // 0 - 4095
	static const int LEDC_FREQUENCY = 5000;

    // 1. Конфигурация аппаратного таймера
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .timer_num        = LEDC_TIMER,
        .duty_resolution  = LEDC_RESOLUTION,
        .freq_hz          = LEDC_FREQUENCY,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // 2. Конфигурация канала ШИМ
    ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_MODE,
        .channel        = LEDC_CHANNEL,
        .timer_sel      = LEDC_TIMER,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = LED_GPIO,
        .duty           = 0,
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

	int step = TOTAL_STEPS - (TOTAL_STEPS / 10);
	bool isFlareNotFade = true;

	TickType_t prevWakeup = 0;
	int64_t ble_resume_at_us = 0;
	dev_channel_t event = DEV_NONE;
	const int64_t BLE_RESUME_AFTER_TCP_MS = 3000;

	while(true)
	{
		const int STEP_DELAY_MS = getHostTxQueue() ? 8 : 20; // so ANIMATION_TIME_MS is TOTAL_STEPS*20 = 1600 ms
		vTaskDelayUntil(&prevWakeup, pdMS_TO_TICKS(STEP_DELAY_MS));

		ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, calculate_log_duty(step));
		ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
		
		step += (isFlareNotFade ? 1 : -1);
		if (step >= TOTAL_STEPS || step <= 0) {
			isFlareNotFade = !isFlareNotFade;
		}

		set_wic_tx_led(false);
		set_wic_rx_led(false);

		// Acts so that WiCAN won't be silent for more than 500 ms.
		// As the result host would respond with PING in case of no-send for over then 3s and also not in bulk-mode.
		//
		if (xTaskGetTickCount() - atomic_load(&host_tx_last_tick) > pdMS_TO_TICKS(500)) { // no send to host for 500ms
			QueueHandle_t* const txQueue = getHostTxQueue();
			if (txQueue && uxQueueMessagesWaiting(*txQueue) == 0) {
				host_tx_task("\r", 0, txQueue);
			}
		}

		const dev_channel_t previous = event;

		if (xQueueReceive(eventTx_Queue, &event, 0) == pdTRUE) {
			if (event != DEV_NONE || !(s_wic_hsi & WIC_HSI_BLE)) {
				ble_resume_at_us = 0;
			}
			else if (previous == DEV_WIFI) {
				ble_resume_at_us = esp_timer_get_time() + BLE_RESUME_AFTER_TCP_MS * 1000LL;
			}

			switch (event) {
				case DEV_UART: {
					if ((s_wic_hsi & (WIC_HSI_WIFI | WIC_HSI_WEB)) != 0) {
						config_server_stop();
						if ((s_wic_hsi & WIC_HSI_WEB) != WIC_HSI_WEB) { // want to see actual WEB status when connecting to USB
							wifi_network_stop();
						}
					}

					if ((s_wic_hsi & WIC_HSI_BLE) == WIC_HSI_BLE) {
						ble_disable();
					}

					break;
				}

				case DEV_BLE: {
					if ((s_wic_hsi & (WIC_HSI_WIFI | WIC_HSI_WEB)) != 0) {
						config_server_stop();
						wifi_network_stop();
					}

					if (ble_need_restart()) {
						ble_disable();
						vTaskDelay(pdMS_TO_TICKS(10));
						ble_enable();
					}

					break;
				}

				case DEV_WIFI:
				case DEV_WIFI_WS: {
					if ((s_wic_hsi & WIC_HSI_BLE) == WIC_HSI_BLE) {
						ble_disable();
					}

					esp_err_t ret = esp_wifi_set_ps(WIFI_PS_NONE);
					if (ret != ESP_OK) {
						ESP_LOGE(TAG, "esp_wifi_set_ps failed: %s", esp_err_to_name(ret));
					} else {
						ESP_LOGW(TAG, "esp_wifi_set_ps set to : %s", "NONE");
					}

					break;
				}

				case DEV_NONE:
				default: {
					if ((s_wic_hsi & (WIC_HSI_WIFI | WIC_HSI_WEB)) != 0) {
						wifi_network_start();
						config_server_restart();

						esp_err_t ret = esp_wifi_set_ps((s_wic_hsi & WIC_HSI_BLE) == WIC_HSI_BLE ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE);
						if (ret != ESP_OK) {
							ESP_LOGE(TAG, "esp_wifi_set_ps failed: %s", esp_err_to_name(ret));
						} else {
							ESP_LOGW(TAG, "esp_wifi_set_ps set to : %s", ((s_wic_hsi & WIC_HSI_BLE) == WIC_HSI_BLE ? "MIN_MODEM" : "NONE"));
						}
					}

					if ((s_wic_hsi & WIC_HSI_BLE) && !ble_resume_at_us) {
						if (ble_need_restart()) {
							ble_disable();
							vTaskDelay(pdMS_TO_TICKS(10));
						}
						ble_enable();
					}

					#if ESP_LOG_MAIN != 0
					{
						multi_heap_info_t info = {0};
						heap_caps_get_info(&info, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); // internal RAM, memory capable to store data or to create new task

						ESP_LOGW(TAG, "DEV_NONE, Memory:alloc=%zu|free=%zu|largest=%zu|min=%zu|bl_alloc=%zu|bl_free=%zu",
							info.total_allocated_bytes, info.total_free_bytes, info.largest_free_block, info.minimum_free_bytes,
							info.allocated_blocks, info.free_blocks
						);
					}
					#endif

					break;
				}
			}
		}
		else if (ble_resume_at_us && esp_timer_get_time() >= ble_resume_at_us) {
			// A queued channel change takes priority. Check the live route as well.
			ble_resume_at_us = 0;
			if ((s_wic_hsi & WIC_HSI_BLE) && !getHostTxQueue()) {
				if (ble_need_restart()) {
					ble_disable();
					vTaskDelay(pdMS_TO_TICKS(10));
				}
				ble_enable();
			}
		}
	}
}

// API (declared in types.h)
void notify_send_status(const bool sent)
{
	if (sent) {
		set_wic_tx_led(true);
	}
}

// API (declared in types.h)
void notify_recv_status()
{
	set_wic_rx_led(true);
}

// API (declared in types.h)
void notify_connection_closed(const dev_channel_t channel)
{
	QueueHandle_t* const txQueue = getHostTxQueue();
	switch (channel) {
		case DEV_UART:
			if (txQueue != &xmsg_uart_tx_queue) {
				ESP_LOGE(TAG, "Unexpected USB disconnected, skipping");
				return;
			}
			break;
		case DEV_BLE:
			if (txQueue != &xmsg_ble_tx_queue) {
				ESP_LOGE(TAG, "Unexpected BLE disconnected, skipping");
				return;
			}
			break;
		case DEV_WIFI:
			if (txQueue != &xMsg_Tx_Queue) {
				ESP_LOGE(TAG, "Unexpected WIFI disconnected, skipping");
				return;
			}
			break;
		case DEV_WIFI_WS:
			if (txQueue != &xmsg_ws_tx_queue) {
				ESP_LOGE(TAG, "Unexpected WEB disconnected, skipping");
				return;
			}
			break;
		case DEV_NONE:
			break;
	}

	clear_perm_commands(true);
	setHostTxQueue(NULL);
	gpio_set_level(PRGEN_GPIO_NUM, 1); // PRGEN 'off'
}

// API (declared in types.h)
bool process_incoming_data(const xdev_buffer* rx_buffer, const size_t timeout_ms, const QueueHandle_t* tx_queue)
{
	// When 'rx_buffer->usLen == 0' then used for overflow indication
	if (rx_buffer->usLen > 0) {
		if (xQueueSend(xMsg_Rx_Queue, rx_buffer, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
			return true;
		}
	}

	if (tx_queue) {
		ESP_LOGE(TAG, "RX overflow (channel %d, TX size = %d)", (int)rx_buffer->dev_channel, uxQueueMessagesWaiting(*tx_queue));

		static const char overflow[] = "rx_overflow_CANERROR\r>";
		if (!tx_enqueue_message(*tx_queue, overflow, sizeof(overflow) - 1, 2)) {
			ESP_LOGE(TAG, "Failed to send overflow message (channel %d)", (int)rx_buffer->dev_channel);
		}
	}
	else {
		ESP_LOGE(TAG, "RX overflow (channel %d)", (int)rx_buffer->dev_channel);
	}

	return false;
}

// API (declared in types.h)
void fill_adapter_name(char* name, const size_t max_size)
{
	// Expecting 'name' is at least 32 bytes: 4('WiC_') + wic_name(up to 14) + 1('.') + 6*2(MAC) + 1('\0') = 32
	if (max_size < 32) {
		return;
	}

	sprintf(name, "WiC_");
	settings_get_string(CFG_WIC_NAME, name + strlen(name), LEN_WIC_NAME);
	if (strlen(name) > 4) {
		strcat(name, ".");
	}

	uint8_t derived_mac_addr[6] = {0};
	ESP_ERROR_CHECK(esp_efuse_mac_get_default(derived_mac_addr));

	int offset = strlen(name);
	for (int i = 0; i < 6; ++i) {
		offset += sprintf(name + offset, "%02x", derived_mac_addr[i]);
	}
}

// API (declared in types.h)
void fill_protocol_info(char* info, const size_t max_size)
{
	QueueHandle_t* const queue = getHostTxQueue();

	if (queue == &xmsg_ble_tx_queue) { // BLE
		ble_protocol_info(info, max_size);
	} else if (queue == &xmsg_uart_tx_queue) { // USB
	} else if (queue == &xMsg_Tx_Queue) { // WIFI
	} else if (queue == &xmsg_ws_tx_queue) { // WEB
	} else { // <unk>
	}
}

// API (declared in types.h)
uint32_t generate_passkey(const uint32_t passkeySalt)
{
	uint8_t input[6 + 4];
	esp_efuse_mac_get_default(input);
	memcpy(input + 6, &passkeySalt, sizeof(passkeySalt));

	uint8_t hash[32] = {0};
	if (mbedtls_sha256(input, sizeof(input), hash, 0) != 0) { // '0' for SHA-256
		return passkeySalt; // fallback
	}

	// Собираем 32-битное число из первых 4 байт хеша (Big-Endian)
	const uint32_t raw_val = ((uint32_t)hash[0] << 24) |
			((uint32_t)hash[1] << 16) |
			((uint32_t)hash[2] << 8)  |
			((uint32_t)hash[3]);

	const uint32_t passkeyPower = (passkeySalt > 1000000 ? 1000000000 : 1000000);
	const uint32_t start = passkeyPower / 10;
	return start + (raw_val % (passkeyPower - start)); // Range 100000..999999 (exactly 6 digits, no leading zeros)
}

#if ESP_LOG_MAIN != 0
static char* ensurePrintable(char* str, const int maxLength)
{
	for (int i = 0; i < maxLength; ++i) {
		if (!isprint((int) str[i])) {
			str[i] = 0;
			break;
		}
	}

	str[maxLength - 1] = 0;
	return str;
}
#endif

void app_main(void)
{
	const esp_err_t settings_status = settings_init();
	if (settings_status != ESP_OK) {
		// Defaults enable only wired access. Never erase provisioned data on boot.
		ESP_LOGE(TAG, "NVS unavailable (%d), UART defaults only", settings_status);
	}
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());

	wican_debug_log_restart();

	gpio_config_t io_output = {
		.mode = GPIO_MODE_OUTPUT, //set as output mode
		.pin_bit_mask = GPIO_OUTPUT_PIN_SEL, //bit mask of the pins to set
	};
	gpio_config(&io_output); //configure GPIO with the given settings

	gpio_config_t io_output_od = {
		.mode = GPIO_MODE_OUTPUT_OD, //set as output only with open-drain mode
		.pin_bit_mask = GPIO_OUTPUT_OD_PIN_SEL, //bit mask of the pins to set
	};
	gpio_config(&io_output_od); //configure GPIO with the given settings

	gpio_set_level(WIC_TX_LED_GPIO_NUM, 0); // WiCAN TX led 'off'
	gpio_set_level(WIC_RX_LED_GPIO_NUM, 1); // WiCAN RX led 'off'
	gpio_set_level(WIC_POWER_LED_GPIO_NUM, 1); // WiCAN Power led 'on'
	gpio_set_level(CAN_TRES_GPIO_NUM, 1); // CAN TR 'off'
	gpio_set_level(GPS_POWER_GPIO_NUM, 0); // GPS power 'off'
	gpio_set_level(PRGEN_GPIO_NUM, 1); // PRGEN 'off'

	char uid[33];

	uint8_t derived_mac_addr[6] = {0};
	ESP_ERROR_CHECK(esp_efuse_mac_get_default(derived_mac_addr));
	sprintf(uid, "%02x%02x%02x%02x%02x%02x",
			derived_mac_addr[0], derived_mac_addr[1], derived_mac_addr[2],
			derived_mac_addr[3], derived_mac_addr[4], derived_mac_addr[5]);
	
	//slcan_init(&host_tx_task);

	can_init(CAN_100K); // one-time initialization, actual CAN bitrate will be set further

	//protocol = config_server_protocol();
	protocol = OBD_ELM327;

	if(protocol == REALDASH)
	{
		int can_datarate = config_server_get_can_rate();
		if(can_datarate != -1)
		{
			can_set_bitrate(can_datarate);
		}
		else
		{
			ESP_LOGE(TAG, "error going to default CAN_500K");
			can_set_bitrate(CAN_500K);
		}

		can_enable();
	}
	else if(protocol == SAVVYCAN)
	{
		gvret_init(&host_tx_task);
		can_enable();
	}
	else if(protocol == OBD_ELM327)
	{
		/*
		can_set_bitrate(can_datarate);
		can_enable();
		*/
		if(config_server_mqtt_en_config() && config_server_mqtt_elm327_log())
		{
			mqtt_elm327_log_en = config_server_mqtt_elm327_log();
			elm327_init(&host_tx_task, log_can_to_mqtt, CAN_TRES_GPIO_NUM, PRGEN_GPIO_NUM);
		}
		else
		{
			elm327_init(&host_tx_task, elm327_log_can, CAN_TRES_GPIO_NUM, PRGEN_GPIO_NUM);
		}

		gps_nmea_init(&host_tx_task);
	}

	if(config_server_mqtt_en_config())
	{
		int can_datarate = config_server_get_can_rate();
		can_set_bitrate(can_datarate);
		xmsg_mqtt_rx_queue = xQueueCreate(32, sizeof(mqtt_can_message_t) );
		can_enable();
		mqtt_init(uid, &xmsg_mqtt_rx_queue);
	}
//	else if(protocol == MQTT)
//	{
//		xmsg_mqtt_rx_queue = xQueueCreate(32, sizeof( twai_message_t) );
//		can_init(CAN_500K);
//		can_enable();
//
//		mqtt_init(uid, &xmsg_mqtt_rx_queue);
//	}

	tx_lock = xSemaphoreCreateMutexStatic(&tx_lock_storage);
	xMsg_Rx_Queue = xQueueCreate(WICAN_RX_QUEUE_SIZE + 10, sizeof( xdev_buffer) ); // common RX queue

    s_wic_hsi = settings_get_int(CFG_WIC_HSI);

    if ((s_wic_hsi & (WIC_HSI_WIFI | WIC_HSI_WEB)) != 0) {
		wifi_network_init();

		xMsg_Tx_Queue = xQueueCreate(96, sizeof( xdev_tx_buffer) ); // TCP TX queue
		xmsg_ws_tx_queue = xQueueCreate(128, sizeof( xdev_tx_buffer) ); // WS TX queue
		config_server_start(&xmsg_ws_tx_queue, &xMsg_Rx_Queue, uid);
	}

	if((s_wic_hsi & WIC_HSI_WIFI) == WIC_HSI_WIFI)
	{
		tcp_server_init(settings_get_int(CFG_WIFI_AP_PORT), &xMsg_Tx_Queue, &xMsg_Rx_Queue,
			settings_get_int(CFG_WIFI_AP_PROTO));
	}

	if((s_wic_hsi & WIC_HSI_BLE) == WIC_HSI_BLE)
	{
		char ble_uid[32]; // sync with wifi_ap_config_t.ssid[32] from 'esp_wifi_types_generic.h'
		fill_adapter_name(ble_uid, sizeof(ble_uid));

		uint32_t pass = settings_get_int(CFG_BLE_PASS);
		xmsg_ble_tx_queue = xQueueCreate(96, sizeof( xdev_tx_buffer) ); // BLE TX queue
		ble_init(&xmsg_ble_tx_queue, &xMsg_Rx_Queue, pass, ble_uid);
	}

	project_hardware_rev = WICAN_USB_V100;
	ESP_LOGI(TAG, "project_hardware_rev: USB");

	xmsg_uart_tx_queue = xQueueCreate(72, sizeof( xdev_tx_buffer) ); // USB / GPS TX queue
	xmsg_kline_tx_queue = xQueueCreate(16, sizeof( xdev_tx_buffer) ); // K-Line TX queue
	xmsg_kline_rx_queue = xQueueCreate(8, sizeof( xdev_buffer) ); // K-Line RX queue
	wc_uart_init(&xmsg_uart_tx_queue, &xMsg_Rx_Queue, &xmsg_kline_tx_queue, &xmsg_kline_rx_queue, GPS_POWER_GPIO_NUM);
	
	elm327_kline_init(&xmsg_kline_tx_queue, &xmsg_kline_rx_queue);

	eventTx_Queue = xQueueCreate(1, sizeof(dev_channel_t));

	xTaskCreate(host_rx_task, "host_rx_task", 1024*7, NULL, 7, NULL);
	xTaskCreate(can_rx_task, "can_rx_task", 1024*3, NULL, 7, NULL);
	xTaskCreate(nmea_rx_task, "nmea_rx_task", 512*5, NULL, 4, NULL);
	xTaskCreate(ping_pong_task, "ping_pong_task", 512*5, NULL, 4, NULL);

	const esp_partition_t *running = esp_ota_get_running_partition();
	esp_ota_img_states_t ota_state;
	if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK) {
		if (ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
			const bool diagnostic_is_ok = (
				xMsg_Rx_Queue != NULL
				&& xmsg_uart_tx_queue != NULL
				&& xmsg_kline_tx_queue != NULL
				&& xmsg_kline_rx_queue != NULL
				&& eventTx_Queue != NULL
			);

			if (diagnostic_is_ok) {
				ESP_LOGI(TAG, "Diagnostics completed successfully! Continuing execution ...");
				esp_ota_mark_app_valid_cancel_rollback();
			} else {
				ESP_LOGE(TAG, "Diagnostics failed! Start rollback to the previous version ...");
				esp_ota_mark_app_invalid_rollback_and_reboot();
			}
		}
	}

	esp_app_desc_t running_app_info;
	if (esp_ota_get_partition_description(running, &running_app_info) == ESP_OK) {
		ESP_LOGI(TAG, "Running firmware version: %s", ensurePrintable(running_app_info.version, sizeof(running_app_info.version)));
		ESP_LOGI(TAG, "Project Name: %s", ensurePrintable(running_app_info.project_name, sizeof(running_app_info.project_name)));
	}

	// temporary disable due to conflict with setup_uart_usb(..) in 'wc_uart.c'
	/*
	uint8_t enable_sleep = 0;
	float sleep_voltage = 13.1f;
	if (project_hardware_rev != WICAN_V210) {
		if (config_server_get_sleep_config()) {
			if (config_server_get_sleep_volt(&sleep_voltage)) {
				enable_sleep = 1;
			}
		}
	}
	sleep_mode_init(enable_sleep, sleep_voltage);
	*/

	// xEventTask = xEventGroupCreate();
	// xTaskCreate(ftp_task, "FTP", 1024*6, NULL, 2, NULL);
	// xEventGroupWaitBits( xEventTask,
	// FTP_TASK_FINISH_BIT, /* The bits within the event group to wait for. */
	// pdTRUE, /* BIT_0 should be cleared before returning. */
	// pdFALSE, /* Don't wait for both bits, either bit will do. */
	// portMAX_DELAY);/* Wait forever. */  
	esp_log_level_set("*", ESP_LOG_MAIN);
}
