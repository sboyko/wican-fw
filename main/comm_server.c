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

#include "esp_log_wican.h"
#include "comm_server.h"
#include "types.h"

#define TAG  __func__

#define PORT_CLOSED_BIT			BIT0
#define PORT_OPEN_BIT			BIT1

const static int TCP_BUF_SIZE = CONFIG_LWIP_TCP_MSS; // 1440

static uint32_t server_port = 0;
static int sock = -1;
int listen_sock;
static EventGroupHandle_t xSocketEventGroup;
static QueueHandle_t *xTX_Queue, *xRX_Queue;
static SemaphoreHandle_t xTCP_Socket_Semaphore;

static uint8_t udp_enable = 0;

static void tcp_rx_task(void *pvParameters)
{
	char* ws_data = malloc(TCP_BUF_SIZE); // no need to clear since task runs forever
    xdev_buffer rx_buffer;
	rx_buffer.dev_channel = DEV_WIFI;

wait_skt_rx:
	xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_OPEN_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */
	while(1)
	{
		const int len = recv(sock, ws_data, TCP_BUF_SIZE, 0);
        //if( xSemaphoreTake( xTCP_Socket_Semaphore, portMAX_DELAY ) )
        {
        	//check if sock still connected?
			if (len < 0) {
				if (errno == EINTR) {
					continue; // Interrupted by a signal, repeating
				}
				xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
				xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
				ESP_LOGE(TAG, "Error occurred during receiving: errno %d", errno);
				//xSemaphoreGive( xTCP_Socket_Semaphore );
				goto wait_skt_rx;

			}
			else if (len == 0) {
				xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
				xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
				ESP_LOGW(TAG, "Connection closed");
				//xSemaphoreGive( xTCP_Socket_Semaphore );
				goto wait_skt_rx;
			}
			else {
				int offset = 0;
				while (offset < len) {
					rx_buffer.usLen = MIN(len - offset, sizeof(rx_buffer.ucElement));
					memcpy(rx_buffer.ucElement, ws_data + offset, rx_buffer.usLen);
					xQueueSend( *xRX_Queue, &rx_buffer, portMAX_DELAY );
					offset += rx_buffer.usLen;
				}

				if (uxQueueMessagesWaiting(*xTX_Queue) > 0) {
					vTaskDelay(pdMS_TO_TICKS(1));
				}
			}
			//xSemaphoreGive( xTCP_Socket_Semaphore );
        }

	}
}

static void tcp_tx_task(void *pvParameters)
{
	char* ws_data = malloc(TCP_BUF_SIZE); // no need to clear since task runs forever
	xdev_buffer tx_buffer;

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
		if (xQueueReceive(*xTX_Queue, &tx_buffer, portMAX_DELAY) != pdTRUE) {
			continue;
		}

		int offset = 0;
		while (true) {
			memcpy(ws_data + offset, tx_buffer.ucElement, tx_buffer.usLen);
			offset += tx_buffer.usLen;

			// hand made Nagle's algorithm but with lower latency
			if (xQueuePeek(*xTX_Queue, &tx_buffer, pdMS_TO_TICKS(3))
					&& offset + tx_buffer.usLen < TCP_BUF_SIZE) {
				if (xQueueReceive(*xTX_Queue, &tx_buffer, 0) != pdTRUE) {
					ESP_LOGE(TAG, "xQueueReceive() fails");
					assert(false);
				}
			} else {
				break;
			}
		}

		//if( xSemaphoreTake( xTCP_Socket_Semaphore, portMAX_DELAY ))
		{
			int to_write = offset;
			while (to_write > 0)
			{
				int written = send(sock, ws_data + (offset - to_write), to_write, 0);
				if (written < 0)
				{
					if (errno == EINTR) {
						continue; // Interrupted by a signal, repeating
					}
					if (errno == ENOMEM) {
						vTaskDelay(pdMS_TO_TICKS(5));
						continue; // retry sending
					}
					ESP_LOGE(TAG, "Error occurred during sending: errno %d", errno);
					xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
					xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
					//xSemaphoreGive( xTCP_Socket_Semaphore );
					goto wait_skt_tx;
				}
				to_write -= written;
			}
			
			//xSemaphoreGive( xTCP_Socket_Semaphore );
		}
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
        if( xSemaphoreTake( xTCP_Socket_Semaphore, portMAX_DELAY ) )
        {
        	//check if sock still connected?
			if (rx_buffer.usLen < 0)
			{
				xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
				xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
				ESP_LOGE(TAG, "Error occurred during receiving: errno %d", errno);
				xSemaphoreGive( xTCP_Socket_Semaphore );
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
			xSemaphoreGive( xTCP_Socket_Semaphore );
        }

	}
}

static void udp_server_tx_task(void *pvParameters)
{
	xdev_buffer tx_buffer;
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
        if( xSemaphoreTake( xTCP_Socket_Semaphore, portMAX_DELAY ) )
        {
			const int err = sendto(listen_sock, tx_buffer.ucElement, tx_buffer.usLen, 0, (struct sockaddr *)&Recv_addr, sizeof(Recv_addr));
			if (err < 0)
			{
				ESP_LOGE(TAG, "Error occurred during sending: errno %d", errno);
				xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
				xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
				xSemaphoreGive( xTCP_Socket_Semaphore );
				goto wait_skt_tx;
			}
	        xSemaphoreGive( xTCP_Socket_Semaphore );
        }
	}
}

char rx_buffer[128];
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
accept_socket:
			sock = accept(listen_sock, (struct sockaddr *)&source_addr, &addr_len);
			if (sock < 0)
			{
				ESP_LOGE(TAG, "Unable to accept connection: errno %d", errno);
				goto accept_socket;
			}
			xEventGroupClearBits(xSocketEventGroup, PORT_CLOSED_BIT);
			
		    int keepAlive = 1; // LwIP stack itself checks the liveness of the TCP connection
			setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &keepAlive, sizeof(keepAlive));
		    int keepIdle = 5; // Start checking the liveness after 5 seconds of silence
			setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &keepIdle, sizeof(keepIdle));
		    int keepInterval = 2; // Repeat checking the liveness every 2 sec
			setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &keepInterval, sizeof(keepInterval));
		    int keepCount = 3; // Terminate TCP connection after 3 failed checks
			setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &keepCount, sizeof(keepCount));
			int nodelay = 1; // Turn off Nagle's algorithm (200 ms delay)
			setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

			// Convert ip address to string
			if (source_addr.ss_family == PF_INET)
			{
				inet_ntoa_r(((struct sockaddr_in *)&source_addr)->sin_addr, addr_str, sizeof(addr_str) - 1);
			}
			ESP_LOGI(TAG, "Socket accepted ip address: %s", addr_str);
			xEventGroupSetBits( xSocketEventGroup, PORT_OPEN_BIT );
			xEventGroupWaitBits(
					  xSocketEventGroup,   /* The event group being tested. */
					  PORT_CLOSED_BIT, /* The bits within the event group to wait for. */
					  pdFALSE,        /* BIT_0 & BIT_4 should be cleared before returning. */
					  pdFALSE,       /* Don't wait for both bits, either bit will do. */
					  portMAX_DELAY );/* Wait a maximum of 100ms for either bit to be set. */
			xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
			ESP_LOGI(TAG, "Socket disconnected...");
			notify_connection_closed(DEV_WIFI);
			shutdown(sock, SHUT_RDWR);
			close(sock);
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

			shutdown(sock, 0);
			close(sock);
			goto CLEAN_UP;

			//////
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

            //////
		}
    }

CLEAN_UP:
    close(listen_sock);
    vTaskDelete(NULL);
}

int8_t tcp_port_open(void)
{
	EventBits_t uxBits;
	if(xSocketEventGroup != NULL)
	{
		uxBits = xEventGroupGetBits(xSocketEventGroup);

		return (uxBits & PORT_OPEN_BIT);
	}
	else return 0;
}
TaskHandle_t xserver_handle = NULL;
TaskHandle_t xtx_handle = NULL;
TaskHandle_t xrx_handle = NULL;
int8_t tcp_server_init(uint32_t port, QueueHandle_t *xTXp_Queue, QueueHandle_t *xRXp_Queue, uint8_t udp_en)
{
	server_port = port;
	xTX_Queue = xTXp_Queue;
	xRX_Queue = xRXp_Queue;
	xTCP_Socket_Semaphore = xSemaphoreCreateMutex();
	xSocketEventGroup = xEventGroupCreate();
	xEventGroupSetBits( xSocketEventGroup, PORT_CLOSED_BIT );
	xEventGroupClearBits( xSocketEventGroup, PORT_OPEN_BIT );
	udp_enable = udp_en;
	xTaskCreate(tcp_server_task, "tcp_server", 1024*3, NULL, 5, &xserver_handle);
	if(!udp_enable)
	{
		xTaskCreate(tcp_rx_task, "tcp_rx_task", 1024*3, NULL, 5, &xrx_handle);
		xTaskCreate(tcp_tx_task, "tcp_tx_task", 1024*3, NULL, 5, &xtx_handle);
	}
	else
	{
		xTaskCreate(udp_server_rx_task, "udp_rx_server", 1024*3, NULL, 5, &xrx_handle);
		xTaskCreate(udp_server_tx_task, "udp_tx_server", 1024*3, NULL, 5, &xtx_handle);
	}
	return 0;
}
void tcp_server_suspend(void)
{
	vTaskSuspend(xserver_handle);
	vTaskSuspend(xtx_handle);
	vTaskSuspend(xrx_handle);
}

void tcp_server_resume(void)
{
	vTaskResume(xserver_handle);
	vTaskResume(xtx_handle);
	vTaskResume(xrx_handle);
}


