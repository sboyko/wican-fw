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
#include <lwip/sockets.h>
#include <esp_timer.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <esp_wifi_ap_get_sta_list.h>
#include <string.h>

#include <stdatomic.h>

#include "esp_log_wican.h"
#include "comm_server.h"
#include "types.h"

#define TAG  __func__

#define PORT_CLOSED_BIT			BIT0
#define PORT_OPEN_BIT			BIT1

static uint32_t server_port = 0;
static atomic_int active_sock = -1;
static atomic_uint tcp_users;
static atomic_uint tcp_session_id = 0;
// Written before publishing active_sock and immutable until tcp_users drains.
static uint8_t tcp_peer_mac[6];
static bool tcp_peer_is_ap_sta;
int listen_sock;
static EventGroupHandle_t xSocketEventGroup;
static QueueHandle_t *xTX_Queue, *xRX_Queue;

static uint8_t udp_enable = 0;

// The server cannot reuse a descriptor until both workers release it.
// Increment before loading active_sock so withdrawal cannot miss a user.
static int tcp_try_acquire(void)
{
	atomic_fetch_add(&tcp_users, 1);
	const int fd = atomic_load(&active_sock);
	if (fd < 0) {
		atomic_fetch_sub(&tcp_users, 1);
	}
	return fd;
}

static int tcp_acquire(void)
{
	const int fd = tcp_try_acquire();
	if (fd < 0) {
		// Let a lower-priority worker finish clearing PORT_OPEN_BIT.
		vTaskDelay(1);
	}
	return fd;
}

static void tcp_release(void)
{
	atomic_fetch_sub(&tcp_users, 1);
}

// Called only while holding a reference. Only the first error signals close.
static void tcp_request_close(int fd)
{
	if (atomic_compare_exchange_strong(&active_sock, &fd, -1)) {
		atomic_fetch_add(&tcp_session_id, 1);
		xEventGroupClearBits(xSocketEventGroup, PORT_OPEN_BIT);
		xEventGroupSetBits(xSocketEventGroup, PORT_CLOSED_BIT);
	}
}

// Resolve once at accept time, while the station is still in the AP list.
// Check the local endpoint too: the listener also accepts connections via STA.
static bool tcp_find_ap_peer(int fd, const struct sockaddr_storage *peer)
{
	struct sockaddr_in local;
	socklen_t len = sizeof(local);
	esp_netif_ip_info_t ap_ip;
	esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
	if (!ap || peer->ss_family != AF_INET ||
			getsockname(fd, (struct sockaddr *)&local, &len) != 0 ||
			esp_netif_get_ip_info(ap, &ap_ip) != ESP_OK ||
			local.sin_addr.s_addr != ap_ip.ip.addr) {
		return false;
	}

	wifi_sta_list_t stations;
	wifi_sta_mac_ip_list_t clients;
	if (esp_wifi_ap_get_sta_list(&stations) != ESP_OK ||
			esp_wifi_ap_get_sta_list_with_ip(&stations, &clients) != ESP_OK) {
		return false;
	}

	const uint32_t ip = ((const struct sockaddr_in *)peer)->sin_addr.s_addr;
	for (int i = 0; i < clients.num; ++i) {
		if (clients.sta[i].ip.addr == ip) {
			memcpy(tcp_peer_mac, clients.sta[i].mac, sizeof(tcp_peer_mac));
			return true;
		}
	}
	return false;
}

void tcp_ap_station_disconnected(const uint8_t mac[6])
{
	// Pin the session through the comparison and close request. No socket
	// operations or delays in the Wi-Fi event loop.
	const int fd = tcp_try_acquire();
	if (fd < 0) {
		return;
	}
	if (tcp_peer_is_ap_sta && memcmp(mac, tcp_peer_mac, sizeof(tcp_peer_mac)) == 0) {
		tcp_request_close(fd);
	}
	tcp_release();
}

static void tcp_rx_task(void *pvParameters)
{
	#define RX_BUF_SIZE  512 //CONFIG_LWIP_TCP_MSS

	char* ws_data = malloc(RX_BUF_SIZE); // no need to clear since task runs forever
	if (ws_data == NULL) {
		vTaskDelete(NULL);
		return;
	}

    xdev_buffer rx_buffer;

wait_skt_rx:
	xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_OPEN_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */
	while(1)
	{
		const int current_sock = tcp_acquire();
		if (current_sock < 0) {
			goto wait_skt_rx;
		}
		const unsigned current_session = atomic_load(&tcp_session_id);
		const int len = recv(current_sock, ws_data, RX_BUF_SIZE, 0);
		const int read_errno = errno;
		if (len < 0 && read_errno == EINTR) {
			tcp_release();
			continue;
		}
		if (len <= 0) {
			tcp_request_close(current_sock);
			tcp_release();
			ESP_LOGW(TAG, "TCP RX closed: len=%d errno=%d", len, len < 0 ? read_errno : 0);
			goto wait_skt_rx;
		}
		tcp_release();

		rx_buffer.dev_channel = DEV_WIFI;
		int offset = 0;
		while (offset < len && atomic_load(&active_sock) == current_sock &&
				current_session == atomic_load(&tcp_session_id)) {
			rx_buffer.usLen = MIN(len - offset, sizeof(rx_buffer.ucElement));
			memcpy(rx_buffer.ucElement, ws_data + offset, rx_buffer.usLen);
			if (!process_incoming_data(&rx_buffer, pdMS_TO_TICKS(100), xTX_Queue)) {
				continue;
			}
			offset += rx_buffer.usLen;
		}
	}
}

static void tcp_tx_task(void *pvParameters)
{
	#define TX_BUF_SIZE  CONFIG_LWIP_TCP_MSS

	char* ws_data = malloc(TX_BUF_SIZE); // no need to clear since task runs forever
	if (ws_data == NULL) {
		vTaskDelete(NULL);
		return;
	}

	xdev_tx_buffer tx_buffer;

wait_skt_tx:
	xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_OPEN_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */
	ESP_LOGI(TAG, "Socket connected...");
	while(1)
	{
		// Never hold a reference across the unbounded wait for the first item.
		if (xQueuePeek(*xTX_Queue, &tx_buffer, portMAX_DELAY) != pdTRUE) {
			continue;
		}
		const int current_sock = tcp_acquire();
		if (current_sock < 0) {
			goto wait_skt_tx;
		}
		if (xQueueReceive(*xTX_Queue, &tx_buffer, 0) != pdTRUE) {
			tcp_release();
			continue;
		}

		const int64_t deadline = esp_timer_get_time() + 3500;

		int offset = 0;
		while (true) {
			memcpy(ws_data + offset, tx_buffer.ucElement, tx_buffer.usLen);
			offset += tx_buffer.usLen;

			if (offset + sizeof(tx_buffer.ucElement) > TX_BUF_SIZE) {
				break;
			}

			const int64_t remain = deadline - esp_timer_get_time();

			TickType_t wait = 0;
			if (remain > 0 && offset < TX_BUF_SIZE / 2) {
				wait = pdMS_TO_TICKS((remain + 999) / 1000);
			}

			if (xQueueReceive(*xTX_Queue, &tx_buffer, wait) != pdTRUE) {
				break;
			}
		}

		int timeoutRetries = 2;
		int nomemRetries = 10;

		int to_write = offset;
		while (to_write > 0 && atomic_load(&active_sock) == current_sock)
		{
			const int64_t t0 = esp_timer_get_time();

			const int written = send(current_sock, ws_data + (offset - to_write), to_write, 0);
			const int send_errno = errno;

			const int64_t dt = esp_timer_get_time() - t0;
			if (dt > 30000) {
				ESP_LOGW(TAG,
					"send: %lld ms, len=%d, written=%d, queue=%u",
					(long long)(dt / 1000),
					to_write,
					written,
					(unsigned)uxQueueMessagesWaiting(*xTX_Queue));
			}

			if (written < 0)
			{
				if (send_errno == EINTR) {
					continue; // Interrupted by a signal, repeating
				}
				else if (send_errno == ENOMEM) {
					ESP_LOGE(TAG, "Error occurred during sending: ENOMEM");

					nomemRetries -= 1;
					if (nomemRetries > 0) {
						vTaskDelay(pdMS_TO_TICKS(3));
						continue; // retry sending
					}
				}
				else if (send_errno == EWOULDBLOCK) {
					ESP_LOGE(TAG, "Error occurred during sending: EWOULDBLOCK");

					timeoutRetries -= 1;
					if (timeoutRetries > 0) {
						continue; // retry sending
					}
				}
				else {
					ESP_LOGE(TAG, "Error occurred during sending: errno %d", send_errno);
				}

				tcp_request_close(current_sock);
				break;
			}
			if (written == 0) {
				tcp_request_close(current_sock);
				break;
			}
			to_write -= written;
		}
		tcp_release();
	}
}

static void udp_server_rx_task(void *pvParameters)
{
    xdev_buffer rx_buffer;

wait_skt_rx:
	xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_OPEN_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */
    struct sockaddr_storage source_addr; // Large enough for both IPv4 or IPv6
    socklen_t socklen = sizeof(source_addr);
//    int len = recvfrom(listen_sock, rx_buffer, sizeof(rx_buffer) - 1, 0, (struct sockaddr *)&source_addr, &socklen);
	while(1)
	{
		rx_buffer.usLen = recvfrom(listen_sock, rx_buffer.ucElement, sizeof(rx_buffer.ucElement), 0, (struct sockaddr *)&source_addr, &socklen);
        {
        	//check if sock still connected?
			if (rx_buffer.usLen < 0)
			{
				xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
				xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
				ESP_LOGE(TAG, "Error occurred during receiving: errno %d", errno);
				goto wait_skt_rx;

			}
			else
			{
				rx_buffer.dev_channel = DEV_WIFI;
				//rx_buffer.ucElement[rx_buffer.usLen] = 0; // Null-terminate whatever is received and treat it like a string
//				ESP_LOGI(TAG, "Received %d bytes: %s", rx_buffer.usLen, rx_buffer.ucElement);
		        //TODO: what happens if blocked for ever?
				xQueueSend( *xRX_Queue, &rx_buffer, portMAX_DELAY );
			}
        }

	}
}

static void udp_server_tx_task(void *pvParameters)
{
	xdev_tx_buffer tx_buffer;
	struct sockaddr_in Recv_addr;

	Recv_addr.sin_family       = AF_INET;
	Recv_addr.sin_port         = htons(server_port);
	Recv_addr.sin_addr.s_addr  = INADDR_BROADCAST;


wait_skt_tx:
	xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_OPEN_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */
	ESP_LOGI(TAG, "Socket connected...");
	while(1)
	{
		xQueueReceive(*xTX_Queue, &tx_buffer, portMAX_DELAY);
//		ESP_LOGI(TAG, "Sending %d bytes: %s", tx_buffer.usLen, tx_buffer.ucElement);
        {
			const int err = sendto(listen_sock, tx_buffer.ucElement, tx_buffer.usLen, 0, (struct sockaddr *)&Recv_addr, sizeof(Recv_addr));
			if (err < 0)
			{
				ESP_LOGE(TAG, "Error occurred during sending: errno %d", errno);
				xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
				xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
				goto wait_skt_tx;
			}
        }
	}
}

static void tcp_server_task(void *pvParameters)
{
    char addr_str[128];
    int addr_family = AF_INET;
    int ip_protocol = 0;
    struct sockaddr_storage dest_addr;


    struct sockaddr_storage source_addr; // Large enough for both IPv4 or IPv6
    socklen_t addr_len = sizeof(source_addr);
//    EventBits_t uxBits;

    if (addr_family == AF_INET)
    {
        struct sockaddr_in *dest_addr_ip4 = (struct sockaddr_in *)&dest_addr;
        dest_addr_ip4->sin_addr.s_addr = htonl(INADDR_ANY);
        dest_addr_ip4->sin_family = AF_INET;
        dest_addr_ip4->sin_port = htons(server_port);
        ip_protocol = IPPROTO_IP;
    }

    if(!udp_enable)
    {
    	listen_sock = socket(addr_family, SOCK_STREAM, ip_protocol);
    }
    else
    {
    	listen_sock = socket(addr_family, SOCK_DGRAM, ip_protocol);
    }

    if (listen_sock < 0)
    {
        ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }
    int opt = 1;
    if(!udp_enable)
    {
    	setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    }
    ESP_LOGI(TAG, "Socket created");

    int err = bind(listen_sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err != 0)
    {
        ESP_LOGE(TAG, "Socket unable to bind: errno %d", errno);
        ESP_LOGE(TAG, "IPPROTO: %d", addr_family);
        goto CLEAN_UP;
    }
    ESP_LOGI(TAG, "Socket bound, port %lu", server_port);

    if(!udp_enable)
    {
		err = listen(listen_sock, 1);
		if (err != 0)
		{
			ESP_LOGE(TAG, "Error occurred during listen: errno %d", errno);
			goto CLEAN_UP;
		}
    }


    while (1)
    {

		if(!udp_enable)
		{
			ESP_LOGI(TAG, "Socket listening");
			int sock;
accept_socket:
			sock = accept(listen_sock, (struct sockaddr *)&source_addr, &addr_len);
			if (sock < 0)
			{
				ESP_LOGE(TAG, "Unable to accept connection: errno %d", errno);
				vTaskDelay(pdMS_TO_TICKS(3));
				goto accept_socket;
			}
			xEventGroupClearBits(xSocketEventGroup, PORT_CLOSED_BIT);
			
		    int keepAlive = 1; // LwIP stack itself checks the liveness of the TCP connection
			if (setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &keepAlive, sizeof(keepAlive)) != 0) {
				ESP_LOGE(TAG, "SO_KEEPALIVE fails: %d", errno);
			}

		    int keepIdle = 5; // Start checking the liveness after 5 seconds of silence
			if (setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &keepIdle, sizeof(keepIdle)) != 0) {
				ESP_LOGE(TAG, "TCP_KEEPIDLE fails: %d", errno);
			}

			int keepInterval = 2; // Repeat checking the liveness every 2 sec
			if (setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &keepInterval, sizeof(keepInterval)) != 0) {
				ESP_LOGE(TAG, "TCP_KEEPINTVL fails: %d", errno);
			}

			int keepCount = 3; // Terminate TCP connection after 3 failed checks
			if (setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &keepCount, sizeof(keepCount)) != 0) {
				ESP_LOGE(TAG, "TCP_KEEPCNT fails: %d", errno);
			}

			int nodelay = 1; // Turn off Nagle's algorithm (200 ms delay)
			if (setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay)) != 0) {
				ESP_LOGE(TAG, "TCP_NODELAY fails: %d", errno);
			}

			struct timeval timeout = {
				.tv_sec = 1,
				.tv_usec = 0
			};
			if (setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) != 0) {
				ESP_LOGE(TAG, "SO_SNDTIMEO fails: %d", errno);
			}

			// Convert ip address to string
			if (source_addr.ss_family == PF_INET)
			{
				inet_ntoa_r(((struct sockaddr_in *)&source_addr)->sin_addr, addr_str, sizeof(addr_str) - 1);
			}
			ESP_LOGI(TAG, "Socket accepted ip address: %s", addr_str);

			tcp_peer_is_ap_sta = tcp_find_ap_peer(sock, &source_addr);
			atomic_store(&active_sock, sock);
			xEventGroupSetBits( xSocketEventGroup, PORT_OPEN_BIT );
			xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_CLOSED_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */
			xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
			ESP_LOGW(TAG, "Socket disconnected...");

			const int current_sock = sock;
			struct linger linger_cfg = {
				.l_onoff = 1,
				.l_linger = 0
			};
			if (setsockopt(current_sock, SOL_SOCKET, SO_LINGER, &linger_cfg, sizeof(linger_cfg)) != 0) {
				ESP_LOGE(TAG, "SO_LINGER fails: %d", errno);
			}

			// Wake a blocked recv/send, then wait for the last reference.
			shutdown(current_sock, SHUT_RDWR);
			while (atomic_load(&tcp_users) != 0) {
				vTaskDelay(1);
			}
			close(current_sock);

			notify_connection_closed(DEV_WIFI);
		}
		else
		{
			ESP_LOGI(TAG, "UDP socket ready");
			xEventGroupClearBits(xSocketEventGroup, PORT_CLOSED_BIT);
			xEventGroupSetBits( xSocketEventGroup, PORT_OPEN_BIT );
            ESP_LOGI(TAG, "Waiting for data");

			xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_CLOSED_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */

			xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
			ESP_LOGI(TAG, "UDP socket error");

			goto CLEAN_UP;

			//////
			/*
            struct sockaddr_storage source_addr; // Large enough for both IPv4 or IPv6
            socklen_t socklen = sizeof(source_addr);
            int len = recvfrom(listen_sock, rx_buffer, sizeof(rx_buffer) - 1, 0, (struct sockaddr *)&source_addr, &socklen);

            // Error occurred during receiving
            if (len < 0)
			{
                ESP_LOGE(TAG, "recvfrom failed: errno %d", errno);
                break;
            }
            // Data received
            else
			{
                // Get the sender's ip address as string
                if (source_addr.ss_family == PF_INET)
				{
                    inet_ntoa_r(((struct sockaddr_in *)&source_addr)->sin_addr, addr_str, sizeof(addr_str) - 1);
                }
				else if (source_addr.ss_family == PF_INET6)
				{
                    //inet6_ntoa_r(((struct sockaddr_in6 *)&source_addr)->sin6_addr, addr_str, sizeof(addr_str) - 1);
                    inet_ntoa_r(((struct sockaddr_in *)&source_addr)->sin_addr, addr_str, sizeof(addr_str) - 1);
                }

                rx_buffer[len] = 0; // Null-terminate whatever we received and treat like a string...
                ESP_LOGI(TAG, "Received %d bytes from %s:", len, addr_str);
                ESP_LOGI(TAG, "%s", rx_buffer);

                int err = sendto(listen_sock, rx_buffer, len, 0, (struct sockaddr *)&source_addr, sizeof(source_addr));
                if (err < 0)
				{
                    ESP_LOGE(TAG, "Error occurred during sending: errno %d", errno);
                    break;
                }
            }
			*/
            //////
		}
    }

CLEAN_UP:
    close(listen_sock);
    vTaskDelete(NULL);
}

bool tcp_port_open()
{
	if (xSocketEventGroup != NULL) {
		return (xEventGroupGetBits(xSocketEventGroup) & PORT_OPEN_BIT) == PORT_OPEN_BIT;
	}
	return false;
}

TaskHandle_t xserver_handle = NULL;
TaskHandle_t xtx_handle = NULL;
TaskHandle_t xrx_handle = NULL;
int8_t tcp_server_init(uint32_t port, QueueHandle_t *xTXp_Queue, QueueHandle_t *xRXp_Queue, uint8_t udp_en)
{
	server_port = port;
	xTX_Queue = xTXp_Queue;
	xRX_Queue = xRXp_Queue;
	xSocketEventGroup = xEventGroupCreate();
	xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
	xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
	udp_enable = udp_en;
	xTaskCreate(tcp_server_task, "tcp_server", 1024*3, NULL, 5, &xserver_handle);
	if(!udp_enable)
	{
		xTaskCreate(tcp_rx_task, "tcp_rx_task", 1024*3, NULL, 6, &xrx_handle);
		xTaskCreate(tcp_tx_task, "tcp_tx_task", 1024*3, NULL, 8, &xtx_handle);
	}
	else
	{
		xTaskCreate(udp_server_rx_task, "udp_rx_server", 1024*3, NULL, 5, &xrx_handle);
		xTaskCreate(udp_server_tx_task, "udp_tx_server", 1024*3, NULL, 5, &xtx_handle);
	}
	return 0;
}
