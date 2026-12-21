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

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_log_wican.h"
#include "can.h"

#define TAG  __func__

static EventGroupHandle_t s_can_event_group = NULL;
#define CAN_ENABLE_BIT 		BIT0

enum bus_state
{
    OFF_BUS,
    ON_BUS
};
static const twai_timing_config_t twai_timing_config[] = {
	{.brp = 800, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 400, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 200, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 128, .tseg_1 = 16, .tseg_2 = 8, .sjw = 3, .triple_sampling = false},
	{.brp = 80, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 40, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 32, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 16, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 8, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false},
	{.brp = 4, .tseg_1 = 16, .tseg_2 = 8, .sjw = 3, .triple_sampling = false},
	{.brp = 4, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false}
};

//static EventGroupHandle_t s_can_event_group;
//
static TimerHandle_t xCAN_EN_Timer;
//static uint8_t silent = 0;
//static uint8_t auto_retransmit = 0;
static uint8_t datarate = CAN_500K;
//static uint32_t mask = 0xFFFFFFFF;
//static uint32_t filter = 0;
static can_cfg_t can_cfg;

// Serialize TX alerts, recovery and driver lifetime. Never hold this lock
// across twai_receive(): RX must drain frames while TX waits for an ACK.
static StaticSemaphore_t can_lock_storage;
static SemaphoreHandle_t can_lock;
// A timeout waiting for the interrupt does not cancel the accepted frame.
static bool tx_pending;

#define TWAI_GENERAL_CONFIG_DEFAULT_V2xx(controller_num, tx_io_num, rx_io_num, op_mode) { \
	.controller_id = controller_num, \
	.mode = op_mode, .tx_io = tx_io_num, .rx_io = rx_io_num, \
	.clkout_io = TWAI_IO_UNUSED, .bus_off_io = TWAI_IO_UNUSED, \
	.tx_queue_len = TX_QUEUE_LENGTH, .rx_queue_len = RX_QUEUE_LENGTH, \
	.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF, \
	.clkout_divider = 0, \
	.intr_flags = ESP_INTR_FLAG_LEVEL1 | ESP_INTR_FLAG_IRAM \
}

static const twai_general_config_t g_config_normal = TWAI_GENERAL_CONFIG_DEFAULT_V2xx(0, CAN_TX_GPIO_NUM, CAN_RX_GPIO_NUM, TWAI_MODE_NORMAL);
static const twai_general_config_t g_config_silent = TWAI_GENERAL_CONFIG_DEFAULT_V2xx(0, CAN_TX_GPIO_NUM, CAN_RX_GPIO_NUM, TWAI_MODE_LISTEN_ONLY);
//static const twai_general_config_t g_config_no_ack = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_GPIO_NUM, CAN_RX_GPIO_NUM, TWAI_MODE_NO_ACK);

static twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

//block tx/rx
static void can_block()
{
	if (xTimerIsTimerActive(xCAN_EN_Timer) != pdFALSE) {
		xTimerReset(xCAN_EN_Timer, 0);
		xTimerStop(xCAN_EN_Timer, 0);
	}

	xEventGroupClearBits(s_can_event_group, CAN_ENABLE_BIT);

	vTaskDelay(pdMS_TO_TICKS(10)); // wait for rx to finish
}

//unblock tx/rx
static void can_unblock()
{
	if (xTimerIsTimerActive(xCAN_EN_Timer) == pdFALSE) {
		xTimerStart(xCAN_EN_Timer, 0);
	} else {
		xTimerReset(xCAN_EN_Timer, 0);
	}
}

void can_enable(void)
{
	xSemaphoreTake(can_lock, portMAX_DELAY);
	if (can_cfg.bus_state == ON_BUS) {
		xSemaphoreGive(can_lock);
		return;
	}

	ESP_LOGW(TAG, "CAN enabling..");

	gpio_set_level(CAN_STDBY_GPIO_NUM, 0);
	twai_timing_config_t *t_config;
	t_config = (twai_timing_config_t *)&twai_timing_config[datarate];
//	t_config = (twai_timing_config_t *)&twai_timing_config[CAN_500K];
//	f_config.acceptance_code = 0;
//	f_config.acceptance_mask = 0xFFFFFFFF;

	f_config.acceptance_code = can_cfg.filter;
	f_config.acceptance_mask = can_cfg.mask;
	f_config.single_filter = true;

	if(can_cfg.silent)
	{
		ESP_ERROR_CHECK(twai_driver_install(&g_config_silent, (const twai_timing_config_t *)t_config, &f_config));
	}
	else
	{
//		ESP_LOGW(TAG, "start normal mode");
		ESP_ERROR_CHECK(twai_driver_install(&g_config_normal, (const twai_timing_config_t *)t_config, &f_config));
	}

	ESP_ERROR_CHECK(twai_start());
	twai_clear_receive_queue();

	can_unblock();
	tx_pending = false;
	can_cfg.bus_state = ON_BUS;
	xSemaphoreGive(can_lock);
}

bool can_disable(void)
{
	xSemaphoreTake(can_lock, portMAX_DELAY);
	if (can_cfg.bus_state == OFF_BUS) {
		xSemaphoreGive(can_lock);
		return true;
	}

	ESP_LOGW(TAG, "CAN disabling..");

	// ESP-IDF cannot stop or uninstall a recovering controller.
	twai_status_info_t status;
	if (twai_get_status_info(&status) != ESP_OK || status.state == TWAI_STATE_RECOVERING) {
		xSemaphoreGive(can_lock);
		ESP_LOGE(TAG, "CAN in recovering state");
		return false;
	}

	can_block();
	if (status.state == TWAI_STATE_RUNNING) {
		if (twai_stop() != ESP_OK) {
			ESP_LOGE(TAG, "CAN stop failed, checking uninstall");
		}
	}
	esp_err_t err = twai_driver_uninstall();
	if (err == ESP_OK) {
		can_cfg.bus_state = OFF_BUS;
		gpio_set_level(CAN_STDBY_GPIO_NUM, 1);
	} else {
		ESP_LOGE(TAG, "twai_driver_uninstall error: %d", err);
		can_unblock();
	}
	xSemaphoreGive(can_lock);
	return err == ESP_OK;
}

void can_set_silent(uint8_t flag)
{
	if(can_cfg.bus_state == ON_BUS)
	{
		return;
	}

	can_cfg.silent = flag;
}
void can_set_loopback(uint8_t flag)
{
	if(can_cfg.bus_state == ON_BUS)
	{
		return;
	}

	can_cfg.loopback = flag;
}

uint8_t can_is_silent(void)
{
	return can_cfg.silent;
}

void can_set_filter(uint32_t f)
{
	if(can_cfg.bus_state == ON_BUS)
	{
		return;
	}

	can_cfg.filter = f;
}

void can_set_mask(uint32_t m)
{
	if(can_cfg.bus_state == ON_BUS)
	{
		return;
	}
	can_cfg.mask = m;
}

void can_set_bitrate(const uint8_t rate)
{
	if(can_cfg.bus_state == ON_BUS || can_cfg.auto_bitrate) {
		return;
	}
	if (rate >= (sizeof(twai_timing_config) / sizeof(twai_timing_config[0]))) {
		return;
	}	
	datarate = rate;
}
uint8_t can_get_bitrate(void)
{
	return datarate;
}
static void vCAN_EN_Callback( TimerHandle_t xTimer )
{
	xEventGroupSetBits(s_can_event_group, CAN_ENABLE_BIT);
}
void can_init(uint8_t bitrate)
{
	if (can_lock == NULL) {
		can_lock = xSemaphoreCreateMutexStatic(&can_lock_storage);
	}
	if(s_can_event_group == NULL)
	{
		s_can_event_group = xEventGroupCreate();
		xCAN_EN_Timer= xTimerCreate
						   ( /* Just a text name, not used by the RTOS
							 kernel. */
							 "CANTimer",
							 /* The timer period in ticks, must be
							 greater than 0. */
							 pdMS_TO_TICKS(10),
							 /* The timers will auto-reload themselves
							 when they expire. */
							 pdFALSE,
							 /* The ID is used to store a count of the
							 number of times the timer has expired, which
							 is initialised to 0. */
							 ( void * ) 0,
							 /* Each timer calls the same callback when
							 it expires. */
							 vCAN_EN_Callback
						   );
	}
	if( xTimerIsTimerActive( xCAN_EN_Timer ) != pdFALSE )
	{
		xTimerStop( xCAN_EN_Timer, 0 );
	}
	
	can_cfg.bus_state = OFF_BUS;
	can_cfg.auto_bitrate = (bitrate == CAN_AUTO ? 1 : 0);

	can_set_bitrate(bitrate);
}


// Called between bounded RX waits or after a TX failure with can_lock held.
// A late BUS_OFF may arrive even after the TX alert wait timed out.
static bool can_recover_if_needed(void)
{
	twai_status_info_t status;
	if (can_cfg.bus_state != ON_BUS || twai_get_status_info(&status) != ESP_OK) {
		return true;
	}
	if (status.state == TWAI_STATE_RUNNING) {
		return false;
	}
	if (status.state == TWAI_STATE_BUS_OFF) {
		ESP_LOGW(TAG, "CAN bus-off, initiating recovery");
		if (twai_initiate_recovery() != ESP_OK) {
			ESP_LOGE(TAG, "CAN recovery failed to start");
		}
	} else if (status.state == TWAI_STATE_STOPPED) {
		// Recovery completed. Discard alerts belonging to the failed TX.
		uint32_t stale;
		twai_read_alerts(&stale, 0);
		tx_pending = false;
		if (twai_start() != ESP_OK) {
			ESP_LOGE(TAG, "CAN restart failed");
		}
	}
	return true;
}

esp_err_t can_receive(twai_message_t *message, TickType_t ticks_to_wait)
{
	esp_err_t ret;
	static uint32_t rx_error;

	xEventGroupWaitBits(s_can_event_group,
							CAN_ENABLE_BIT,
							pdFALSE,
							pdFALSE,
							portMAX_DELAY);

	ret = twai_receive(message, can_cfg.auto_bitrate ? pdMS_TO_TICKS(10) : ticks_to_wait);
	if (ret == ESP_OK) {
		rx_error = 0;
		return ret;
	}

	if (xSemaphoreTake(can_lock, 0) != pdTRUE) {
		return ret;
	}
	const bool recovering = can_recover_if_needed();
	xSemaphoreGive(can_lock);
	if (recovering) {
		rx_error = 0;
		return ret;
	}

	if (can_cfg.auto_bitrate && ++rx_error >= 120) {
		rx_error = 0;
		if (can_disable()) {
			can_cfg.silent = 1;
			datarate = (datarate + 1) % (CAN_1000K + 1);
			can_enable();
		}
	}
	return ret;
}

esp_err_t can_send(twai_message_t *message, TickType_t ticks_to_wait)
{
	xSemaphoreTake(can_lock, portMAX_DELAY);
	esp_err_t result = ESP_ERR_INVALID_STATE;
	if (can_cfg.bus_state == ON_BUS && (xEventGroupGetBits(s_can_event_group) & CAN_ENABLE_BIT)) {
		uint32_t alerts = 0;
		// Alerts are shared by all sends. Consume the previous completion
		// before submitting another frame, even when it arrived late.
		if (tx_pending) {
			if (twai_read_alerts(&alerts, 0) != ESP_OK || (alerts & TWAI_ALERT_BUS_OFF) ||
					!(alerts & (TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED))) {
				can_recover_if_needed();
				xSemaphoreGive(can_lock);
				return ESP_ERR_INVALID_STATE;
			}
			tx_pending = false;
		}

		result = twai_transmit(message, ticks_to_wait);
		if (result == ESP_OK) {
			tx_pending = true;
			alerts = 0;
			result = twai_read_alerts(&alerts, pdMS_TO_TICKS(30));
			if (result == ESP_OK && !(alerts & TWAI_ALERT_BUS_OFF) &&
					(alerts & (TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED))) {
				tx_pending = false;
				if (alerts & TWAI_ALERT_TX_FAILED) {
					result = ESP_FAIL;
				}
			} else {
				// Reserve ESP_ERR_TIMEOUT for failure to enqueue.
				result = ESP_ERR_INVALID_STATE;
			}
		}
		if (result != ESP_OK && can_recover_if_needed()) {
			// Do not retry a frame from the failed session.
			result = ESP_ERR_INVALID_STATE;
		}
	}
	xSemaphoreGive(can_lock);
	return result;
}

bool can_is_enabled(void)
{
	twai_status_info_t status;
	xSemaphoreTake(can_lock, portMAX_DELAY);
	const bool enabled = can_cfg.bus_state == ON_BUS &&
		(xEventGroupGetBits(s_can_event_group) & CAN_ENABLE_BIT) &&
		twai_get_status_info(&status) == ESP_OK && status.state == TWAI_STATE_RUNNING;
	xSemaphoreGive(can_lock);
	return enabled;
}
