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

#pragma once

#define WICAN_RX_QUEUE_SIZE	100 // size of the input messages queue (used for all protocols)
#define DEV_BUFFER_LENGTH	64

typedef enum
{
	DEV_WIFI = 0,
	DEV_WIFI_WS,
	DEV_BLE,
	DEV_UART,

	DEV_NONE = 100,
} dev_channel_t;

typedef struct __xdev_buffer
{
	int16_t usLen;
	uint8_t ucElement[DEV_BUFFER_LENGTH];
	uint8_t dev_channel;
} xdev_buffer;

typedef struct
{
	uint8_t usLen;
	uint8_t ucElement[32];
} xdev_tx_buffer;

_Static_assert(sizeof(xdev_tx_buffer) == 33, "Unexpected TX queue item size");

// Enqueue a complete message, including any delimiters. Length is in bytes.
bool tx_enqueue_message(QueueHandle_t queue, const char *data, size_t length, uint32_t timeout_ms);

// Updates status of recent send() task (both CAN and K-Line).
// Called from elm327 commands processor.
void notify_send_status(const bool sent);

// Updates status of recent receive() task (both CAN and K-Line).
// Called from elm327 commands processor.
void notify_recv_status();

// Updates connection status with 'channel'.
// Note that some channels cannot detect closing event (USB for example).
void notify_connection_closed(const dev_channel_t channel);

// Channel identified by 'rx_buffer->dev_channel' has got new data.
// Put data to common RX queue. In case it is full notify 'overflow' to channel 'tx_queue' (if not NULL).
bool process_incoming_data(const xdev_buffer* rx_buffer, const size_t timeout_ms, const QueueHandle_t* tx_queue);

// Fills adapter name for BLE and Wifi_AP.
// Adapter name format is 'WiC_<config_server_get_wic_name()>.<MAC_address>' (i.e. 'WiC_MyName.562e5fd68549').
void fill_adapter_name(char* name, const size_t max_size);

// Fills information about currently active protocol
void fill_protocol_info(char* info, const size_t max_size);

// Generate passkey (Ble and WiFi) based on device MAC address
uint32_t generate_passkey(const uint32_t passkeySalt);

