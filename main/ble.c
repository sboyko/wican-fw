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
#include <driver/gpio.h>
#include <esp_bt.h>
#include <esp_bt_main.h>
#include <esp_gap_ble_api.h>
#include <esp_gatts_api.h>
#include <esp_gatt_common_api.h>
#include <esp_mac.h>
#include <esp_timer.h>

#include <stdatomic.h>

#include "esp_log_wican.h"

#include "types.h"
#include "ble.h"
#include "config_server.h"
#include "wican_settings.h"
#include "elm327.h"

#define TAG  __func__

/* Attributes State Machine */
enum
{
    IDX_SERVICE_COMM,
    
	IDX_CHAR_COMM_TX,
    IDX_VALUE_COMM_TX, // connects to 'xBle_RX_Queue'

    IDX_CHAR_COMM_RX,
    IDX_VALUE_COMM_RX, // connects to 'xBle_TX_Queue'
    IDX_CHAR_DESC_COMM_RX, // Rx CCCD

    IDX_CHAR_BLE_STATUS,
    IDX_VALUE_BLE_STATUS,

    HRS_IDX_NB,
};

#define ADV_CONFIG_FLAG                           (1 << 0)
#define SCAN_RSP_CONFIG_FLAG                      (1 << 1)

#define CONN_PARAMS_DELAY_US        2000000U // 2 sec
#define CONN_PARAMS_UPDATE_RETRIES  2U
#define CONN_PARAMS_INTERVAL_MIN    6U  // 7.5 ms
#define CONN_PARAMS_INTERVAL_MAX    12U // 15 ms
#define CONN_PARAMS_LATENCY         0U
#define CONN_PARAMS_TIMEOUT         400U // 4 sec

#define HEART_PROFILE_NUM                         1
#define HEART_PROFILE_APP_IDX                     0
#define ESP_HEART_RATE_APP_ID                     0x55
#define HEART_RATE_SVC_INST_ID                    0
#define EXT_ADV_HANDLE                            0
#define NUM_EXT_ADV_SET                           1
#define EXT_ADV_DURATION                          0
#define EXT_ADV_MAX_EVENTS                        0

// see https://punchthrough.com/maximizing-ble-throughput-part-3-data-length-extension-dle-2/
//
// MIN: In Bluetooth 4.0, BLE was introduced with a maximum payload of 33 bytes (not including Access Address and CRC fields). 
// Each layer in the protocol stack takes its cut:
//  2 bytes for packet header (type and length),
//  4 bytes for MIC (when encryption is enabled),
//  4 bytes for L2CAP header (channel ID and packet length),
// ATT protocol is left with 23 bytes, which is the default and minimal MTU for ATT protocol.
// With an ATT write request (or notification), 3 bytes are used by command type and attribute ID, _20_ bytes are left for the attribute data.
//
// MAX: Using packet length extension introduced in Bluetooth 4.2:
// Up to 251 bytes at the radio level (255 with MIC), so _244_ bytes available for attribute data.
//

// Each BLE packet has 3 header bytes, so the actual amount of data that can be sent is (MTU - 3).
#define BLE_LOCAL_MTU           517
#define BLE_ATT_DATA_MIN_SIZE   20
#define BLE_ATT_DATA_MAX_SIZE   512
// Actual ATT MTU and chosen notification limit are different quantities.
#define BLE_TX_CHUNK_LIMIT      495
_Static_assert(BLE_TX_CHUNK_LIMIT >= 20 && BLE_TX_CHUNK_LIMIT <= BLE_ATT_DATA_MAX_SIZE,
               "Invalid notification limit");

static uint8_t dev_name[32] = {0}; // sync with ESP_GAP_DEVICE_NAME_MAX(32)
static uint8_t manufacturer[]="Abit";

static uint16_t profile_handle_table[HRS_IDX_NB];
static TaskHandle_t xble_handle = NULL;
//static uint8_t *ext_adv_raw_data;
//static uint8_t ext_adv_raw_data[64] = {
//        0x02, 0x01, 0x06,
//        0x02, 0x0a, 0xeb, 0x03, 0x03, 0xab, 0xcd,
//        0x11, 0X09,0x00
//};

//static esp_ble_gap_ext_adv_t ext_adv[1] = {
//    [0] = {EXT_ADV_HANDLE, EXT_ADV_DURATION, EXT_ADV_MAX_EVENTS},
//};

static uint8_t adv_config_done = 0;

static esp_ble_adv_params_t heart_rate_adv_params = {
    .adv_int_min       = 0x30, // advertising min interval, Time = interval * 0.625 ms (absolute minimum BLE advertising interval is 20 ms)
    .adv_int_max       = 0x50, // advertising max interval, Time = interval * 0.625 ms (absolute maximum BLE advertising interval is 10.24 seconds)
    .adv_type          = ADV_TYPE_IND,
    .own_addr_type     = BLE_ADDR_TYPE_RPA_PUBLIC,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static uint8_t sec_service_uuid[16] = {
    /* LSB <--------------------------------------------------------------------------------> MSB */
    //first uuid, 16bit, [12],[13] is the value
//    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x18, 0x0D, 0x00, 0x00,
	0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0xe0, 0xfe, 0x00, 0x00,
};

static esp_ble_adv_data_t heart_rate_adv_config = {
    .set_scan_rsp = false,
    .include_txpower = false,
    .min_interval = ESP_BLE_CONN_INT_MIN, // 7.5 мс (предпочтительный интервал для клиента)
    .max_interval = 0x0C, // 15 мс
    .appearance = 0x00,
    .service_uuid_len = sizeof(sec_service_uuid),
    .p_service_uuid = sec_service_uuid,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

// config scan response data
static esp_ble_adv_data_t heart_rate_scan_rsp_config = {
    .set_scan_rsp = true,
    .include_name = true,
    .manufacturer_len = sizeof(manufacturer),
    .p_manufacturer_data = manufacturer,
};

static EventGroupHandle_t s_ble_event_group = NULL;
#define BLE_CONNECTED_BIT 			BIT0
#define BLE_CONGEST_BIT				BIT1
// esp_ble_gap_ext_adv_params_t ext_adv_params_2M = {
//     .type = ESP_BLE_GAP_SET_EXT_ADV_PROP_CONNECTABLE,
//     .interval_min = 0x20,
//     .interval_max = 0x20,
//     .channel_map = ADV_CHNL_ALL,
//     .filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
//     .primary_phy = ESP_BLE_GAP_PHY_1M,
//     .max_skip = 0,
//     .secondary_phy = ESP_BLE_GAP_PHY_2M,
//     .sid = 0,
//     .scan_req_notif = false,
//     .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
// };

struct gatts_profile_inst {
    esp_gatts_cb_t gatts_cb;
    uint16_t gatts_if;
    uint16_t app_id;
    uint16_t conn_id;
    uint16_t service_handle;
    esp_gatt_srvc_id_t service_id;
    uint16_t char_handle;
    esp_bt_uuid_t char_uuid;
    esp_gatt_perm_t perm;
    esp_gatt_char_prop_t property;
    uint16_t descr_handle;
    esp_bt_uuid_t descr_uuid;
};

static void gatts_profile_event_handler(esp_gatts_cb_event_t event,
                                        esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);

/* One gatt-based profile one app_id and one gatts_if, this array will store the gatts_if returned by ESP_GATTS_REG_EVT */
static struct gatts_profile_inst heart_rate_profile_tab[HEART_PROFILE_NUM] = {
    [HEART_PROFILE_APP_IDX] = {
        .gatts_cb = gatts_profile_event_handler,
        .gatts_if = ESP_GATT_IF_NONE,       /* Not get the gatt_if, so initial is ESP_GATT_IF_NONE */
    },

};

static QueueHandle_t *xBle_TX_Queue = NULL, *xBle_RX_Queue = NULL;
static esp_ble_conn_update_params_t conn_params = {0};
static esp_timer_handle_t conn_params_timer = NULL;
static uint8_t conn_params_retry_count = 0;
static esp_timer_handle_t phy_timer = NULL;
static uint8_t phy_retry_count = 0;
static atomic_uint ble_tx_session = 0;
// Since the default MTU size is 23 this is initially set to 20
static atomic_uint ble_max_data_size = BLE_ATT_DATA_MIN_SIZE;
typedef struct {
    esp_gatt_conn_params_t conn;
    uint16_t mtu, tx_dle, rx_dle;
    uint8_t tx_phy, rx_phy;
} ble_link_info_t;

static portMUX_TYPE link_lock = portMUX_INITIALIZER_UNLOCKED;
static ble_link_info_t link_info = { .mtu = 23 };

static const char *link_phy_name(unsigned phy)
{
    switch (phy) {
    case 1: return "1M";
    case 2: return "2M";
    case 3: return "Coded";
    default: return "?";
    }
}

// One interval unit is 125 hundredths of a millisecond.
#define BLE_MS_ARGS(v) ((unsigned)(v) * 125U / 100U), ((unsigned)(v) * 125U % 100U)

static void link_reset(const esp_gatt_conn_params_t *initial)
{
    ble_link_info_t fresh = { .mtu = 23 };
    if (initial) fresh.conn = *initial;
    portENTER_CRITICAL(&link_lock);
    link_info = fresh;
    atomic_store(&ble_max_data_size, BLE_ATT_DATA_MIN_SIZE);
    portEXIT_CRITICAL(&link_lock);
}

static void link_read_phy(void)
{
    esp_err_t err = esp_ble_gap_read_phy(conn_params.bda);
    if (err != ESP_OK) ESP_LOGW(TAG, "Read PHY request: %s", esp_err_to_name(err));
}

static void link_save_phy(unsigned tx, unsigned rx)
{
    portENTER_CRITICAL(&link_lock);
    link_info.tx_phy = tx;
    link_info.rx_phy = rx;
    portEXIT_CRITICAL(&link_lock);
    ESP_LOGW(TAG, "PHY TX=%s RX=%s", link_phy_name(tx), link_phy_name(rx));
}


/* Service */
static const uint16_t GATTS_UUID_COMM_SERVICE      = 0xfee0;
static const uint16_t GATTS_UUID_COMM_CHAR_TX      = 0xfee1;
static const uint16_t GATTS_UUID_COMM_CHAR_RX      = 0xfee2;
static const uint16_t GATTS_UUID_BLE_STATUS        = 0xfee3;

static const uint16_t primary_service_uuid         = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t character_declaration_uuid   = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t character_client_config_uuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
//static const uint8_t char_prop_read                = ESP_GATT_CHAR_PROP_BIT_READ;
static const uint8_t char_prop_notify_ind          = ESP_GATT_CHAR_PROP_BIT_NOTIFY | ESP_GATT_CHAR_PROP_BIT_INDICATE;
static const uint8_t char_prop_write               = ESP_GATT_CHAR_PROP_BIT_WRITE_NR | ESP_GATT_CHAR_PROP_BIT_WRITE;
static const uint8_t char_prop_read_write_notify   = ESP_GATT_CHAR_PROP_BIT_WRITE_NR | ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
//static const uint8_t char_prop_read_write          = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_READ;
static const uint8_t heart_measurement_ccc[2]      = {0x00, 0x00}; // 2-bte (16-bit) array that manages characteristic 'subscription'
#define CHAR_DECLARATION_SIZE       (sizeof(uint8_t))
//#define SVC_INST_ID                 0
static const uint8_t no_value = 0;
static uint16_t spp_conn_id = 0xffff;
static esp_gatt_if_t spp_gatts_if = 0xff;
static atomic_bool ble_stopping = false;
static atomic_bool reinit_scheduled = false;

/* Full Database Description - Used to add attributes into the database */
static const esp_gatts_attr_db_t gatt_db[HRS_IDX_NB] =
{
	    // Service Declaration
	    [IDX_SERVICE_COMM] =
	    {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&primary_service_uuid, ESP_GATT_PERM_READ,
			sizeof(GATTS_UUID_COMM_SERVICE), sizeof(GATTS_UUID_COMM_SERVICE), (uint8_t *)&GATTS_UUID_COMM_SERVICE}},

	    // Characteristic Declaration
	    [IDX_CHAR_COMM_TX] =
	    {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
	    	CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_write}},

	    // Characteristic Value
	    [IDX_VALUE_COMM_TX] =
	    {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_UUID_COMM_CHAR_TX, ESP_GATT_PERM_WRITE_ENC_MITM,
			BLE_ATT_DATA_MIN_SIZE, 0, NULL}},

	    // Characteristic Declaration
	    [IDX_CHAR_COMM_RX] =
	    {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
	    	CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_notify_ind}},

	    // Characteristic Value
	    [IDX_VALUE_COMM_RX] =
	    {{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_UUID_COMM_CHAR_RX, ESP_GATT_PERM_READ_ENC_MITM,
			BLE_ATT_DATA_MIN_SIZE, 0, NULL}},

	    // Client Characteristic Configuration Descriptor
		// WinRt runtime requires existing of CCCD to subscribe for notifications on Rx characteristic
	    [IDX_CHAR_DESC_COMM_RX]  =
	    {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE_ENC_MITM,
	      sizeof(heart_measurement_ccc), sizeof(heart_measurement_ccc), (uint8_t *)heart_measurement_ccc}},

		// Characteristic Declaration
		[IDX_CHAR_BLE_STATUS] =
		{{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
			CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&char_prop_read_write_notify}},

		// Characteristic Value
		[IDX_VALUE_BLE_STATUS] =
		{{ESP_GATT_RSP_BY_APP}, {ESP_UUID_LEN_16, (uint8_t *)&GATTS_UUID_BLE_STATUS, ESP_GATT_PERM_READ_ENC_MITM | ESP_GATT_PERM_WRITE_ENC_MITM,
			CHAR_DECLARATION_SIZE, CHAR_DECLARATION_SIZE, (uint8_t *)&no_value}},

};

#if ESP_LOG_MAIN != 0
static char* esp_key_type_to_str(esp_ble_key_type_t key_type)
{
   char *key_str = NULL;
   switch(key_type) {
	case ESP_LE_KEY_NONE:
		key_str = "ESP_LE_KEY_NONE";
		break;
	case ESP_LE_KEY_PENC:
		key_str = "ESP_LE_KEY_PENC";
		break;
	case ESP_LE_KEY_PID:
		key_str = "ESP_LE_KEY_PID";
		break;
	case ESP_LE_KEY_PCSRK:
		key_str = "ESP_LE_KEY_PCSRK";
		break;
	case ESP_LE_KEY_PLK:
		key_str = "ESP_LE_KEY_PLK";
		break;
	case ESP_LE_KEY_LLK:
		key_str = "ESP_LE_KEY_LLK";
		break;
	case ESP_LE_KEY_LENC:
		key_str = "ESP_LE_KEY_LENC";
		break;
	case ESP_LE_KEY_LID:
		key_str = "ESP_LE_KEY_LID";
		break;
	case ESP_LE_KEY_LCSRK:
		key_str = "ESP_LE_KEY_LCSRK";
		break;
	default:
		key_str = "INVALID BLE KEY TYPE";
		break;

   }

   return key_str;
}

static char* esp_auth_req_to_str(esp_ble_auth_req_t auth_req)
{
   char *auth_str = NULL;
   switch(auth_req) {
	case ESP_LE_AUTH_NO_BOND:
		auth_str = "ESP_LE_AUTH_NO_BOND";
		break;
	case ESP_LE_AUTH_BOND:
		auth_str = "ESP_LE_AUTH_BOND";
		break;
	case ESP_LE_AUTH_REQ_MITM:
		auth_str = "ESP_LE_AUTH_REQ_MITM";
		break;
	case ESP_LE_AUTH_REQ_BOND_MITM:
		auth_str = "ESP_LE_AUTH_REQ_BOND_MITM";
		break;
	case ESP_LE_AUTH_REQ_SC_ONLY:
		auth_str = "ESP_LE_AUTH_REQ_SC_ONLY";
		break;
	case ESP_LE_AUTH_REQ_SC_BOND:
		auth_str = "ESP_LE_AUTH_REQ_SC_BOND";
		break;
	case ESP_LE_AUTH_REQ_SC_MITM:
		auth_str = "ESP_LE_AUTH_REQ_SC_MITM";
		break;
	case ESP_LE_AUTH_REQ_SC_MITM_BOND:
		auth_str = "ESP_LE_AUTH_REQ_SC_MITM_BOND";
		break;
	default:
		auth_str = "INVALID BLE AUTH REQ";
		break;
   }

   return auth_str;
}
#endif

static void logBtDeviceAddress(const char* logPrefix, const esp_bd_addr_t bd_addr, const esp_ble_addr_type_t bd_addr_type)
{
	ESP_LOGI(logPrefix, "type(%d) "MACSTR, bd_addr_type, MAC2STR(bd_addr));
}

static void show_bonded_devices(void)
{
#if ESP_LOG_MAIN != 0
    int dev_num = esp_ble_get_bond_device_num();
	if (dev_num < 0) {
		ESP_LOGE(TAG, "esp_ble_get_bond_device_num() fails, count: %d", dev_num);
		return;
	}
	if (dev_num == 0) {
		ESP_LOGW(TAG, "esp_ble_get_bond_device_num() returns no devices");
		return;
	}

    esp_ble_bond_dev_t *dev_list = (esp_ble_bond_dev_t *)malloc(sizeof(esp_ble_bond_dev_t) * dev_num);
    if (esp_ble_get_bond_device_list(&dev_num, dev_list) != ESP_OK) {
	    ESP_LOGE(TAG, "esp_ble_get_bond_device_list() fails, count: %d", dev_num);
	}

    for (int i = 0; i < dev_num; i++) {
		logBtDeviceAddress("Ble bonded", dev_list[i].bd_addr, dev_list[i].bd_addr_type);
    }

    free(dev_list);
#endif
}

static void __attribute__((unused)) remove_all_bonded_devices(void)
{
    int dev_num = esp_ble_get_bond_device_num();
	if (dev_num < 0) {
		ESP_LOGE(TAG, "esp_ble_get_bond_device_num() fails, count: %d", dev_num);
		return;
	}
	if (dev_num == 0) {
		ESP_LOGW(TAG, "esp_ble_get_bond_device_num() returns no devices");
		return;
	}

    esp_ble_bond_dev_t *dev_list = (esp_ble_bond_dev_t *)malloc(sizeof(esp_ble_bond_dev_t) * dev_num);
    if (esp_ble_get_bond_device_list(&dev_num, dev_list) != ESP_OK) {
	    ESP_LOGE(TAG, "esp_ble_get_bond_device_list() fails, count: %d", dev_num);
	}
    for (int i = 0; i < dev_num; i++) {
        if (esp_ble_remove_bond_device(dev_list[i].bd_addr) != ESP_OK) {
			ESP_LOGE(TAG, "esp_ble_remove_bond_device() fails");
		}
    }

    free(dev_list);
}

bool ble_connected()
{
	if (s_ble_event_group != NULL) {
		return (xEventGroupGetBits(s_ble_event_group) & BLE_CONNECTED_BIT) == BLE_CONNECTED_BIT;
	}
	return false;
}

static bool ble_tx_ready()
{
	if (atomic_load(&ble_stopping)) {
        return false;
    }
	if (!ble_connected()) {
		return false;
	}
	return (xEventGroupGetBits(s_ble_event_group) & BLE_CONGEST_BIT) == 0;
}

static esp_err_t ble_send(uint8_t* buf, uint16_t buf_len, int charactValueIndex)
{
	if (buf == NULL || buf_len == 0) {
		return ESP_ERR_INVALID_ARG;
	}

	return esp_ble_gatts_send_indicate(spp_gatts_if, spp_conn_id,
		profile_handle_table[charactValueIndex], buf_len, buf, false);
}

static bool start_advertising()
{
	const esp_err_t status = esp_ble_gap_start_advertising(&heart_rate_adv_params);
	if (status != ESP_OK) {
		ESP_LOGE(TAG, "esp_ble_gap_start_advertising() fails: %d", status);
	//} else {
	//	ESP_LOGI(TAG, "esp_ble_gap_start_advertising() done");
	}
	return status == ESP_OK;
}

static bool conn_params_suitable(const uint16_t interval, const uint16_t latency)
{
	return interval >= CONN_PARAMS_INTERVAL_MIN
		&& interval <= CONN_PARAMS_INTERVAL_MAX
		&& latency == CONN_PARAMS_LATENCY;
}

// Переход на 2 Мбит/с (если в ПК адаптер Bluetooth 5.0+)
static void phy_timer_cb(void *arg)
{
    if (!ble_connected() || atomic_load(&ble_stopping) || phy_retry_count >= 3) {
        return;
    }
    phy_retry_count++;

	esp_err_t ret = esp_ble_gap_set_preferred_phy(
		conn_params.bda,                 // MAC-адрес подключенного устройства
		0,                               // Использовать заданные маски TX/RX
		ESP_BLE_GAP_PHY_2M_PREF_MASK,    // Предпочтительный TX: 2M
		ESP_BLE_GAP_PHY_2M_PREF_MASK,    // Предпочтительный RX: 2M
		ESP_BLE_GAP_PHY_OPTIONS_NO_PREF  // Опции кодирования (нужны только для Coded PHY)
	);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Set preferred PHY failed: %s", esp_err_to_name(ret));
	}
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    ESP_LOGW(TAG, "gap_event = %d", event);

    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        adv_config_done &= (~ADV_CONFIG_FLAG);
        if (adv_config_done == 0) {
            start_advertising();
        }
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
        adv_config_done &= (~SCAN_RSP_CONFIG_FLAG);
        if (adv_config_done == 0) {
			start_advertising();
        }
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        //advertising start complete event to indicate advertising start successfully or failed
        if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "advertising start failed, error status = %x", param->adv_start_cmpl.status);
        } else {
	        ESP_LOGI(TAG, "advertising start success");
		}
        break;
    case ESP_GAP_BLE_PASSKEY_REQ_EVT:                           /* passkey request event */
        ESP_LOGI(TAG, "ESP_GAP_BLE_PASSKEY_REQ_EVT");
        /* Call the following function to input the passkey which is displayed on the remote device */
        //esp_ble_passkey_reply(heart_rate_profile_tab[HEART_PROFILE_APP_IDX].remote_bda, true, 0x00);
        break;
    case ESP_GAP_BLE_OOB_REQ_EVT: {
        ESP_LOGI(TAG, "ESP_GAP_BLE_OOB_REQ_EVT");
        uint8_t tk[16] = {1}; //If you paired with OOB, both devices need to use the same tk
        esp_ble_oob_req_reply(param->ble_security.ble_req.bd_addr, tk, sizeof(tk));
        break;
    }
    case ESP_GAP_BLE_LOCAL_IR_EVT:                               /* BLE local IR event */
        ESP_LOGI(TAG, "ESP_GAP_BLE_LOCAL_IR_EVT");
        break;
    case ESP_GAP_BLE_LOCAL_ER_EVT:                               /* BLE local ER event */
        ESP_LOGI(TAG, "ESP_GAP_BLE_LOCAL_ER_EVT");
        break;
    case ESP_GAP_BLE_NC_REQ_EVT:
        /* The app will receive this evt when the IO has DisplayYesNO capability and the peer device IO also has DisplayYesNo capability.
        show the passkey number to the user to confirm it with the number displayed by peer device. */
        esp_ble_confirm_reply(param->ble_security.ble_req.bd_addr, true);
        
        break;
    case ESP_GAP_BLE_SEC_REQ_EVT:
        /* send the positive(true) security response to the peer device to accept the security request.
        If not accept the security request, should send the security response with negative(false) accept value*/
        esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;
    case ESP_GAP_BLE_PASSKEY_NOTIF_EVT:  ///the app will receive this evt when the IO  has Output capability and the peer device IO has Input capability.
        ///show the passkey number to the user to input it in the peer device.
        
        break;
    case ESP_GAP_BLE_KEY_EVT:
        //shows the ble key info share with peer device to the user.
        ESP_LOGI(TAG, "key type = %s", esp_key_type_to_str(param->ble_security.ble_key.key_type));
        break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT: {
        if(!param->ble_security.auth_cmpl.success) {
            ESP_LOGW(TAG, "auth fail: 0x%x",param->ble_security.auth_cmpl.fail_reason);
			break;
        } else {
            ESP_LOGI(TAG, "auth mode = %s",esp_auth_req_to_str(param->ble_security.auth_cmpl.auth_mode));
        }
		logBtDeviceAddress("Ble auth", param->ble_security.auth_cmpl.bd_addr, param->ble_security.auth_cmpl.addr_type);
        show_bonded_devices();

		if (phy_timer != NULL) {
			esp_timer_stop(phy_timer);
			esp_timer_start_once(phy_timer, 300000ULL);
		} else {
			phy_timer_cb(NULL);
		}

		break;
    }
    case ESP_GAP_BLE_REMOVE_BOND_DEV_COMPLETE_EVT: {
        ESP_LOGD(TAG, "ESP_GAP_BLE_REMOVE_BOND_DEV_COMPLETE_EVT status = %d", param->remove_bond_dev_cmpl.status);
        ESP_LOGI(TAG, "ESP_GAP_BLE_REMOVE_BOND_DEV");
        ESP_LOGI(TAG, "-----ESP_GAP_BLE_REMOVE_BOND_DEV----");
        ESP_LOG_BUFFER_HEX(TAG, (void *)param->remove_bond_dev_cmpl.bd_addr, sizeof(esp_bd_addr_t));
        ESP_LOGI(TAG, "------------------------------------");
        break;
    }
    case ESP_GAP_BLE_SET_LOCAL_PRIVACY_COMPLETE_EVT:
        if (param->local_privacy_cmpl.status != ESP_BT_STATUS_SUCCESS){
            ESP_LOGE(TAG, "config local privacy failed, error status = %x", param->local_privacy_cmpl.status);
            break;
        }

        esp_err_t ret = esp_ble_gap_config_adv_data(&heart_rate_adv_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_ble_gap_config_adv_data(advertising) fails: %s", esp_err_to_name(ret));
        } else {
            adv_config_done |= ADV_CONFIG_FLAG;
        }

        ret = esp_ble_gap_config_adv_data(&heart_rate_scan_rsp_config);
        if (ret != ESP_OK) {
			ESP_LOGE(TAG, "esp_ble_gap_config_adv_data(scan_rsp) fails: %s", esp_err_to_name(ret));
        } else {
            adv_config_done |= SCAN_RSP_CONFIG_FLAG;
        }

        break;

	case ESP_GAP_BLE_SET_PKT_LENGTH_COMPLETE_EVT: {
        if (!ble_connected()) break;
        if (param->pkt_data_length_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "DLE status=%d", param->pkt_data_length_cmpl.status);
			atomic_store(&reinit_scheduled, true);
            break;
        }
        unsigned tx = param->pkt_data_length_cmpl.params.tx_len;
        unsigned rx = param->pkt_data_length_cmpl.params.rx_len;
        portENTER_CRITICAL(&link_lock);
        link_info.tx_dle = tx;
        link_info.rx_dle = rx;
        portEXIT_CRITICAL(&link_lock);
        ESP_LOGW(TAG, "DLE TX=%u RX=%u", tx, rx);
        break;
    }
    case ESP_GAP_BLE_PHY_UPDATE_COMPLETE_EVT:
        if (!ble_connected() || memcmp(param->phy_update.bda, conn_params.bda, ESP_BD_ADDR_LEN)) {
			break;
		}

		const esp_bt_status_t status = param->phy_update.status;

		if (status == ESP_BT_STATUS_SUCCESS) {
			link_save_phy(param->phy_update.tx_phy, param->phy_update.rx_phy);
		} else if (
			status == ESP_BT_STATUS_HCI_DIFF_TRANSACTION_COLLISION ||
			status == ESP_BT_STATUS_HCI_LMP_ERR_TRANS_COLLISION)
		{
			ESP_LOGE(TAG, "PHY collision, status=%d (0x%X)", status, (unsigned)status);

			if (phy_retry_count < 3) {
				esp_timer_stop(phy_timer);
				esp_timer_start_once(phy_timer, 500000ULL);
			} else {
				link_read_phy();
			}
		} else {
            ESP_LOGE(TAG, "PHY update status=%d (0x%X)", status, (unsigned)status);
            link_read_phy();
        }
        break;

    case ESP_GAP_BLE_READ_PHY_COMPLETE_EVT:
        if (!ble_connected() || memcmp(param->read_phy.bda, conn_params.bda, ESP_BD_ADDR_LEN)) {
			break;
		}

        if (param->read_phy.status == ESP_BT_STATUS_SUCCESS) {
            link_save_phy(param->read_phy.tx_phy, param->read_phy.rx_phy);
        } else {
            ESP_LOGW(TAG, "PHY read status=%d", param->read_phy.status);
        }
        break;

    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT: {
        if (!ble_connected()) {
			break;
		}

        const bool ok = param->update_conn_params.status == ESP_BT_STATUS_SUCCESS;

        if (ok) {
            portENTER_CRITICAL(&link_lock);
            link_info.conn.interval = param->update_conn_params.conn_int;
            link_info.conn.latency = param->update_conn_params.latency;
            link_info.conn.timeout = param->update_conn_params.timeout;
            portEXIT_CRITICAL(&link_lock);
            ESP_LOGW(TAG, "ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT, interval=%u.%02ums, min=%u.%02ums, max=%u.%02ums, latency=%u, timeout=%ums",
                     BLE_MS_ARGS(param->update_conn_params.conn_int),
                     BLE_MS_ARGS(param->update_conn_params.min_int),
                     BLE_MS_ARGS(param->update_conn_params.max_int),
                     (unsigned)param->update_conn_params.latency,
                     (unsigned)param->update_conn_params.timeout * 10U);
        } else {
            ESP_LOGE(TAG, "ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT, update status=%d", param->update_conn_params.status);
        }

        if (conn_params_timer) {
            esp_timer_stop(conn_params_timer);
            if (conn_params_retry_count < CONN_PARAMS_UPDATE_RETRIES &&
                (!ok || !conn_params_suitable(param->update_conn_params.conn_int,
                                              param->update_conn_params.latency))) {
                esp_timer_start_once(conn_params_timer, CONN_PARAMS_DELAY_US);
            }
        }
        break;
    }

    default:
        break;
    }
}

// Connection parameters setup callback
static void conn_params_timer_cb(void *arg)
{
	if (!ble_connected()) {
		return;
	}
	conn_params_retry_count += 1;

	conn_params.latency = CONN_PARAMS_LATENCY;
	conn_params.min_int = CONN_PARAMS_INTERVAL_MIN;
	conn_params.max_int = CONN_PARAMS_INTERVAL_MAX;
	conn_params.timeout = CONN_PARAMS_TIMEOUT;

	esp_err_t err = esp_ble_gap_update_conn_params(&conn_params);
	if (err == ESP_OK) {
		ESP_LOGW(TAG, "Requesting conn params update (attempt %u/%u), int_min = %d , int_max = %d , latency = %d , timeout = %d",
			conn_params_retry_count, CONN_PARAMS_UPDATE_RETRIES,
			conn_params.min_int, conn_params.max_int, conn_params.latency, conn_params.timeout);
	} else {
		ESP_LOGE(TAG, "esp_ble_gap_update_conn_params failed: %s", esp_err_to_name(err));
	}
}

static void gatts_profile_event_handler(esp_gatts_cb_event_t event,
                                        esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
	xdev_buffer rx_buffer;
    ESP_LOGI(TAG, "gatts_event = %d", event);

    switch (event) {
        case ESP_GATTS_REG_EVT:
            esp_ble_gap_set_device_name((const char*)dev_name);
            //generate a resolvable random address
            esp_ble_gap_config_local_privacy(true);
            esp_ble_gatts_create_attr_tab(gatt_db, gatts_if,
                                      HRS_IDX_NB, HEART_RATE_SVC_INST_ID);
            break;
        case ESP_GATTS_READ_EVT:
            ESP_LOGI(TAG, "ESP_GATTS_READ_EVT");
            if(profile_handle_table[IDX_VALUE_BLE_STATUS] == param->read.handle)
            {
				esp_gatt_rsp_t rsp = {0};
            	rsp.attr_value.handle = param->read.handle;
            	rsp.attr_value.len = 1;
            	rsp.attr_value.value[0] = ((settings_get_int(CFG_WIC_HSI) & WIC_HSI_BLE) == WIC_HSI_BLE);
				const esp_err_t result = esp_ble_gatts_send_response(gatts_if, param->read.conn_id, param->read.trans_id, ESP_GATT_OK, &rsp);
				if (result != ESP_OK) {
					ESP_LOGE(TAG, "esp_ble_gatts_send_response(status) fails: %d", result);
				}
            }
            break;
        case ESP_GATTS_WRITE_EVT:
            //ESP_LOGI(TAG, "ESP_GATTS_WRITE_EVT, write value:");
            //ESP_LOG_BUFFER_HEX(TAG, param->write.value, param->write.len);

            if(profile_handle_table[IDX_VALUE_COMM_TX] == param->write.handle)
            {
				rx_buffer.dev_channel = DEV_BLE;

				int offset = 0;
				while (offset < param->write.len) {
					rx_buffer.usLen = MIN(param->write.len - offset, sizeof(rx_buffer.ucElement));
					memcpy(rx_buffer.ucElement, param->write.value + offset, rx_buffer.usLen);
					if (!process_incoming_data(&rx_buffer, 5, xBle_TX_Queue)) {
						atomic_store(&reinit_scheduled, true);
						break;
					}
					offset += rx_buffer.usLen;
				}

				if (param->write.need_rsp) {
					esp_gatt_rsp_t rsp = {0};
					rsp.attr_value.handle = param->write.handle;
					const esp_gatt_status_t status = (offset < param->write.len ? ESP_GATT_INSUF_RESOURCE : ESP_GATT_OK);
					const esp_err_t result = esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, status, &rsp);
					if (result != ESP_OK) {
						ESP_LOGE(TAG, "esp_ble_gatts_send_response(tx) fails: %d", result);
					} else {
						ESP_LOGW(TAG, "response sent");
					}
				}
			}
            else if(profile_handle_table[IDX_VALUE_BLE_STATUS] == param->write.handle)
            {
            	if(param->write.len == 1 && (param->write.value[0] == 0 || param->write.value[0] == 1))
            	{
            		config_server_set_ble_config(param->write.value[0]);
					if (ble_send(param->write.value, 1, IDX_VALUE_BLE_STATUS) != ESP_OK) {
                    ESP_LOGE(TAG, "BLE status notification failed");
                }
            	}
            }
			else if(profile_handle_table[IDX_CHAR_DESC_COMM_RX] == param->write.handle)
			{
				ESP_LOGW(TAG, "Write Rx CCCD, data: %02X %02X",
					param->write.len > 0 ? (int)param->write.value[0] : 0xFF,
					param->write.len > 1 ? (int)param->write.value[1] : 0xFF);

				if (param->write.len > 0 && param->write.value[0] == 0x00) { // Disable All notifications
					notify_connection_closed(DEV_BLE);
				}
			}
            break;
        case ESP_GATTS_EXEC_WRITE_EVT:
            break;
        case ESP_GATTS_MTU_EVT: {
            unsigned mtu = param->mtu.mtu;
            if (mtu < 23 || param->mtu.conn_id != spp_conn_id) break;
            unsigned chunk = MIN(mtu - 3U, BLE_TX_CHUNK_LIMIT);
            portENTER_CRITICAL(&link_lock);
            link_info.mtu = mtu;
            atomic_store(&ble_max_data_size, chunk);
            portEXIT_CRITICAL(&link_lock);
            ESP_LOGW(TAG, "ATT MTU=%u, TX chunk=%u", mtu, chunk);

			// Максимальный размер физического пакета (Data Length Extension)
			esp_err_t ret = esp_ble_gap_set_pkt_data_len(conn_params.bda, 251);
			if (ret != ESP_OK) {
				ESP_LOGE(TAG, "Set maximum LE data packet failed: %s", esp_err_to_name(ret));
			}

			break;
        }
        case ESP_GATTS_CONF_EVT:
            break;
        case ESP_GATTS_UNREG_EVT:
            break;
        case ESP_GATTS_DELETE_EVT:
            break;
        case ESP_GATTS_START_EVT:
            break;
        case ESP_GATTS_STOP_EVT:
            break;
        case ESP_GATTS_CONNECT_EVT:
			// esp_bd_addr_t local_addr;
			// uint8_t local_addr_type;
			// if (esp_ble_gap_get_local_used_addr(local_addr, &local_addr_type) == ESP_OK) {
			// 	logBtDeviceAddress("Ble local", local_addr, local_addr_type);
			// }
			// logBtDeviceAddress("Ble remote", param->connect.remote_bda, param->connect.ble_addr_type);

			ESP_LOGW(TAG, "ESP_GATTS_CONNECT_EVT, conn_id=%u, interval=%u (%u.%02u ms), latency=%u, timeout=%u (%u ms)",
				param->connect.conn_id,
				param->connect.conn_params.interval,
				BLE_MS_ARGS(param->connect.conn_params.interval),
				param->connect.conn_params.latency,
				param->connect.conn_params.timeout,
				param->connect.conn_params.timeout * 10);

			link_reset(&param->connect.conn_params);
			memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));

			conn_params_retry_count = 0;
			phy_retry_count = 0;
			
			if (!conn_params_suitable(param->connect.conn_params.interval, param->connect.conn_params.latency)) {
				if (conn_params_timer != NULL) {
					esp_timer_stop(conn_params_timer);
					esp_timer_start_once(conn_params_timer, CONN_PARAMS_DELAY_US);
				} else {
					conn_params_timer_cb(NULL);
				}
			}

    	    spp_conn_id = param->connect.conn_id;
    	    spp_gatts_if = gatts_if;

    	    atomic_fetch_add(&ble_tx_session, 1);
            xEventGroupSetBits(s_ble_event_group, BLE_CONNECTED_BIT);
            link_read_phy();
            // start security connect with peer device when receive the connect event sent by the master
            esp_err_t ret = esp_ble_set_encryption(conn_params.bda, ESP_BLE_SEC_ENCRYPT_MITM);
			if (ret != ESP_OK) {
				ESP_LOGE(TAG, "Set BLE security failed: %s", esp_err_to_name(ret));
			}
            break;
        case ESP_GATTS_DISCONNECT_EVT:
			// Error 61 (0x3d) means "CONNECTION TERMINATED DUE TO MIC FAILURE". 
			// The Message Integrity Check (MIC) is a 4-bytes extra field added to the BLE packet when encryption is enabled. 
            ESP_LOGW(TAG, "ESP_GATTS_DISCONNECT_EVT, disconnect reason 0x%x", param->disconnect.reason);
			if (param->disconnect.reason != ESP_GATT_CONN_TERMINATE_PEER_USER && param->disconnect.reason != ESP_GATT_CONN_TERMINATE_LOCAL_HOST) {
				atomic_store(&reinit_scheduled, true);
			}

			if (conn_params_timer != NULL) {
				esp_timer_stop(conn_params_timer);
			}
			if (phy_timer != NULL) {
				esp_timer_stop(phy_timer);
			}

			xEventGroupClearBits(s_ble_event_group, BLE_CONNECTED_BIT | BLE_CONGEST_BIT);
			link_reset(NULL);
            notify_connection_closed(DEV_BLE);

            // start advertising again when missing the connect
			if (!atomic_load(&ble_stopping)) {
				start_advertising();
			}
            break;
        case ESP_GATTS_OPEN_EVT:
            break;
        case ESP_GATTS_CANCEL_OPEN_EVT:
            break;
        case ESP_GATTS_CLOSE_EVT:
            break;
        case ESP_GATTS_LISTEN_EVT:
            break;
        case ESP_GATTS_CONGEST_EVT:
            if (param->congest.congested)
            {
//                can_send_notify = false;
            	xEventGroupSetBits(s_ble_event_group, BLE_CONGEST_BIT);
            }
            else
            {
            	xEventGroupClearBits(s_ble_event_group, BLE_CONGEST_BIT);
//                can_send_notify = true;
//                xSemaphoreGive(gatts_semaphore);
            }
            break;
        case ESP_GATTS_CREAT_ATTR_TAB_EVT: {
            ESP_LOGI(TAG, "GATT Service attribute handles: %d",param->add_attr_tab.num_handle);
            if (param->create.status == ESP_GATT_OK){
                if(param->add_attr_tab.num_handle == HRS_IDX_NB) {
                    memcpy(profile_handle_table, param->add_attr_tab.handles,
                    sizeof(profile_handle_table));
                    esp_ble_gatts_start_service(profile_handle_table[IDX_SERVICE_COMM]);
                }else{
                    ESP_LOGE(TAG, "Create attribute table abnormally, num_handle (%d) doesn't equal to HRS_IDX_NB(%d)",
                         param->add_attr_tab.num_handle, HRS_IDX_NB);
                }
            }else{
                ESP_LOGE(TAG, "Create attribute table failed, error code = %x", param->create.status);
            }
        break;
    }

        default:
           break;
    }
}

static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                                esp_ble_gatts_cb_param_t *param)
{
    /* If event is register event, store the gatts_if for each profile */
    if (event == ESP_GATTS_REG_EVT) {
        if (param->reg.status == ESP_GATT_OK) {
            heart_rate_profile_tab[HEART_PROFILE_APP_IDX].gatts_if = gatts_if;
        } else {
            ESP_LOGI(TAG, "Reg app failed, app_id %04x, status %d\n",
                    param->reg.app_id,
                    param->reg.status);
            return;
        }
    }

    do {
        int idx;
        for (idx = 0; idx < HEART_PROFILE_NUM; idx++) {
            if (gatts_if == ESP_GATT_IF_NONE || /* ESP_GATT_IF_NONE, not specify a certain gatt_if, need to call every profile cb function */
                    gatts_if == heart_rate_profile_tab[idx].gatts_if) {
                if (heart_rate_profile_tab[idx].gatts_cb) {
                    heart_rate_profile_tab[idx].gatts_cb(event, gatts_if, param);
                }
            }
        }
    } while (0);
}

static void ble_disconnect()
{
	if (ble_connected()) {
		const esp_err_t ret = esp_ble_gap_disconnect(conn_params.bda);
		if (ret == ESP_OK) {
			ESP_LOGI(TAG, "esp_ble_gap_disconnect() done");

			const int64_t deadline = esp_timer_get_time() + 500*1000; // 500ms
			while (ble_connected() && esp_timer_get_time() < deadline) {
				vTaskDelay(pdMS_TO_TICKS(5));
			}
		} else {
			ESP_LOGW(TAG, "esp_ble_gap_disconnect() failed: %s", esp_err_to_name(ret));
		}
	}

	vTaskDelay(pdMS_TO_TICKS(10));
}


// One retained queue item and one pending notification. Only the TX task
// owns this state. Retrying a rejected submission must reuse identical bytes.
typedef struct {
    xdev_tx_buffer item;
    size_t pos;
    uint16_t len;
    uint8_t bytes[BLE_TX_CHUNK_LIMIT];
} ble_tx_state_t;

static bool ble_stage(ble_tx_state_t *s, uint16_t limit)
{
    if (s->len) return true;
    if (s->pos == (size_t)s->item.usLen) {
        // This call advances ELM's WAIT counter even if there is no TX data.
        int n = elm327_rx_queue_size(xBle_RX_Queue);
        if (n >= 0) {
            int written = snprintf((char *)s->bytes, sizeof(s->bytes), "WAIT_%d\r", n);
            if (written > 0 && written <= limit) {
                s->len = (uint16_t)written;
                return true;
            }
        }
    }

    while (s->len < limit) {
        if (s->pos == (size_t)s->item.usLen) {
            // Keep the 4 ms idle poll for UDS. Never delay a partial response.
            if (xQueueReceive(*xBle_TX_Queue, &s->item,
                              s->len ? 0 : pdMS_TO_TICKS(4)) != pdTRUE) break;
            s->pos = 0;
            if (s->item.usLen <= 0 ||
                (size_t)s->item.usLen > sizeof(s->item.ucElement)) {
                ESP_LOGE(TAG, "Invalid BLE TX length %d", s->item.usLen);
                s->item.usLen = 0;
                break;
            }
        }
        size_t count = (size_t)s->item.usLen - s->pos;
        size_t space = limit - s->len;
        if (count > space) count = space;
        memcpy(s->bytes + s->len, s->item.ucElement + s->pos, count);
        s->pos += count;
        s->len += count;
    }
    return s->len != 0;
}

static void ble_task(void *pvParameters)
{
    (void)pvParameters;
    static ble_tx_state_t state;
    unsigned session = 0;
    unsigned failures = 0;
    bool aborted = false;
    for (;;) {
        xEventGroupWaitBits(s_ble_event_group, BLE_CONNECTED_BIT,
                            pdFALSE, pdFALSE, portMAX_DELAY);
        unsigned current = atomic_load(&ble_tx_session);
        if (session != current) {
            session = current;
            state.len = state.pos = state.item.usLen = 0;
            failures = 0;
            aborted = false;
        }
        if (aborted) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (!ble_tx_ready() || !esp_ble_get_cur_sendable_packets_num(spp_conn_id)) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        if (!ble_stage(&state, atomic_load(&ble_max_data_size))) continue;
        // A queue wait may have spanned disconnection or congestion.
        if (session != atomic_load(&ble_tx_session) || !ble_tx_ready()) continue;
        esp_err_t err = ble_send(state.bytes, state.len, IDX_VALUE_COMM_RX);
        if (err == ESP_OK) {
            state.len = 0;
            failures = 0;
        } else {
            if (ble_tx_ready() && ++failures >= 16) {
                ESP_LOGE(TAG, "BLE TX aborted after repeated failures: %d", err);
                aborted = true;
                ble_disconnect();
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}

void ble_init(QueueHandle_t *xTXp_Queue, QueueHandle_t *xRXp_Queue, uint32_t passkey, char* uid)
{
	static uint32_t ble_pass_key = 0;
	esp_err_t ret;

	atomic_store(&ble_stopping, false);

	if(dev_name[0] == 0)
	{
		if (!uid || !*uid || strlen(uid) >= sizeof(dev_name)) {
            ESP_LOGE(TAG, "Invalid BLE device name");
            return;
        }
        memcpy(dev_name, uid, strlen(uid) + 1);
		ble_pass_key = generate_passkey(passkey);
		
	}

	if(xBle_TX_Queue == NULL)
	{
		xBle_TX_Queue = xTXp_Queue;
	}
	if(xBle_RX_Queue == NULL)
	{
		xBle_RX_Queue = xRXp_Queue;
	}

	if(s_ble_event_group == NULL)
	{
		s_ble_event_group = xEventGroupCreate();
	}

	if (conn_params_timer == NULL) {
		const esp_timer_create_args_t timer_args = {
			.callback = &conn_params_timer_cb,
			.arg = NULL,
			.dispatch_method = ESP_TIMER_TASK,
			.name = "conn_params_timer"
		};
		ESP_ERROR_CHECK(esp_timer_create(&timer_args, &conn_params_timer));
	}

	if (phy_timer == NULL) {
		const esp_timer_create_args_t timer_args = {
			.callback = &phy_timer_cb,
			.arg = NULL,
			.dispatch_method = ESP_TIMER_TASK,
			.name = "phy_timer"
		};
		ESP_ERROR_CHECK(esp_timer_create(&timer_args, &phy_timer));
	}

	xEventGroupClearBits(s_ble_event_group, BLE_CONNECTED_BIT | BLE_CONGEST_BIT);
//	ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

	esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
	ret = esp_bt_controller_init(&bt_cfg);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bt_controller_init failed: %s", esp_err_to_name(ret));
		return;
	}
	ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bt_controller_enable failed: %s", esp_err_to_name(ret));
		return;
	}

	esp_bluedroid_config_t cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
	ret = esp_bluedroid_init_with_cfg(&cfg);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bluedroid_init_with_cfg failed: %s", esp_err_to_name(ret));
		return;
	}
	ret = esp_bluedroid_enable();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bluedroid_enable failed: %s", esp_err_to_name(ret));
		return;
	}

	ret = esp_ble_gatts_register_callback(gatts_event_handler);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_ble_gatts_register_callback(gatts) failed: %s", esp_err_to_name(ret));
		return;
	}
	ret = esp_ble_gap_register_callback(gap_event_handler);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_ble_gap_register_callback(gap) failed: %s", esp_err_to_name(ret));
		return;
	}
	ret = esp_ble_gatts_app_register(ESP_HEART_RATE_APP_ID);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_ble_gatts_app_register(HEART_RATE) failed: %s", esp_err_to_name(ret));
		return;
	}

    // The documentation on how this works is not clear. It is used in the ESP
	// SPP server demo. From experimentation, the value set here is sometimes
	// sent back to us via the ESP_GATTS_MTU_EVT. Only when it is sent back,
	// does it mean the MTU has been increased from the default of 23. From
	// looking at the ESP code its max value is 517.
	//
	// Tested configurations:
	// - Realdash on Android: this value is sent back
	// - ble-serial on MacOS: this value is sent back
	// - Carscanner on Android: this value is not sent back. And based on
	//   experimentation the message length is capped at 20 bytes which is
	//   consistent with the default MTU setting of 23.
    ret = esp_ble_gatt_set_local_mtu(BLE_LOCAL_MTU);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gatt_set_local_mtu failed: %s", esp_err_to_name(ret));
    }
	/* set the security iocap & auth_req & key size & init key response key parameters to the stack*/
	esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_MITM_BOND;     //bonding with peer device after authentication
	esp_ble_io_cap_t iocap = ESP_IO_CAP_OUT;           //set the IO capability to No output No input
	uint8_t key_size = 16;      //the key size should be 7~16 bytes
	uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
	uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
	uint8_t auth_option = ESP_BLE_ONLY_ACCEPT_SPECIFIED_AUTH_DISABLE;
	uint8_t oob_support = ESP_BLE_OOB_DISABLE;

	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_CLEAR_STATIC_PASSKEY, &ble_pass_key, sizeof(uint32_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_CLEAR_STATIC_PASSKEY) failed: %s", esp_err_to_name(ret));
    }
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_SET_STATIC_PASSKEY, &ble_pass_key, sizeof(uint32_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_SET_STATIC_PASSKEY) failed: %s", esp_err_to_name(ret));
    }
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_AUTHEN_REQ_MODE) failed: %s", esp_err_to_name(ret));
    }
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_IOCAP_MODE) failed: %s", esp_err_to_name(ret));
    }
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_MAX_KEY_SIZE) failed: %s", esp_err_to_name(ret));
    }
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_ONLY_ACCEPT_SPECIFIED_SEC_AUTH, &auth_option, sizeof(uint8_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_ONLY_ACCEPT_SPECIFIED_SEC_AUTH) failed: %s", esp_err_to_name(ret));
    }
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_OOB_SUPPORT, &oob_support, sizeof(uint8_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_OOB_SUPPORT) failed: %s", esp_err_to_name(ret));
    }

	/* If your BLE device acts as a Slave, the init_key means you hope which types of key of the master should distribute to you,
	and the response key means which key you can distribute to the master;
	If your BLE device acts as a master, the response key means you hope which types of key of the slave should distribute to you,
	and the init key means which key you can distribute to the slave. */
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_SET_INIT_KEY) failed: %s", esp_err_to_name(ret));
    }
	ret = esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_gap_set_security_param(BLE_SM_SET_RSP_KEY) failed: %s", esp_err_to_name(ret));
    }

	if (xble_handle == NULL) {
		xTaskCreate(ble_task, "ble_task", 1024*3, NULL, 5, &xble_handle);
	}

	atomic_store(&reinit_scheduled, false);
}

void ble_disable()
{
	// A TCP reconnect can arrive before the deferred BLE restart.
	if (atomic_exchange(&ble_stopping, true)) {
		return;
	}

	ESP_LOGW(TAG, "disable ble");

	ble_disconnect();

	xEventGroupClearBits(s_ble_event_group, BLE_CONNECTED_BIT | BLE_CONGEST_BIT);

	esp_err_t ret = esp_bluedroid_disable();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bluedroid_disable failed: %s", esp_err_to_name(ret));
	}
	ret = esp_bluedroid_deinit();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bluedroid_deinit failed: %s", esp_err_to_name(ret));
	}
	ret = esp_bt_controller_disable();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bt_controller_disable failed: %s", esp_err_to_name(ret));
	}
	ret = esp_bt_controller_deinit();
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "esp_bt_controller_deinit failed: %s", esp_err_to_name(ret));
	}
}

void ble_enable()
{
	if (atomic_load(&ble_stopping)) {
		ESP_LOGW(TAG, "enable ble");
		ble_init(0,0,0,0);
	} else {
		ESP_LOGW(TAG, "ble already enabled");
	}
}

bool ble_need_restart()
{
	return atomic_load(&reinit_scheduled);
}

void ble_protocol_info(char *info, const size_t max_size)
{
    if (!info || !max_size) return;
    portENTER_CRITICAL(&link_lock);
    const ble_link_info_t v = link_info;
    const unsigned chunk = atomic_load(&ble_max_data_size);
    portEXIT_CRITICAL(&link_lock);

    char tx[6] = "?", rx[6] = "?";
    if (v.tx_dle) snprintf(tx, sizeof(tx), "%u", (unsigned)v.tx_dle);
    if (v.rx_dle) snprintf(rx, sizeof(rx), "%u", (unsigned)v.rx_dle);
    snprintf(info, max_size,
             "BLE:interval=%u.%02ums,latency=%u,timeout=%ums,\n"
             "mtu=%u,tx_chunk=%u,tx_phy=%s,rx_phy=%s,\n"
             "tx_dle=%s,rx_dle=%s_",
             BLE_MS_ARGS(v.conn.interval), (unsigned)v.conn.latency,
             (unsigned)v.conn.timeout * 10U, (unsigned)v.mtu, chunk,
             link_phy_name(v.tx_phy), link_phy_name(v.rx_phy), tx, rx);
}
