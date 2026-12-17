// Copyright 2015-2018 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "esp_websocket_client.h"
#include "esp_transport.h"
#include "esp_transport_tcp.h"
#include "esp_transport_ssl.h"
#include "esp_tls.h"
#include "esp_transport_ws.h"
/* using uri parser */
#include "http_parser.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "esp_log_wican.h"
#include "esp_timer.h"
#include <errno.h>
#include <sys/param.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/select.h>

#define TAG  __func__

#define WEBSOCKET_TCP_DEFAULT_PORT      (80)
#define WEBSOCKET_SSL_DEFAULT_PORT      (443)
#define WEBSOCKET_BUFFER_SIZE_BYTE      (1024)
#define WEBSOCKET_RECONNECT_TIMEOUT_MS  (2*1000)
#define WEBSOCKET_TASK_PRIORITY         (5)
#define WEBSOCKET_TASK_STACK            (4*1024)
#define WEBSOCKET_NETWORK_TIMEOUT_MS    (5*1000)
#define WEBSOCKET_PING_INTERVAL_SEC     (15)
#define WEBSOCKET_EVENT_QUEUE_SIZE      (1)
#define WEBSOCKET_PINGPONG_TIMEOUT_SEC  (30)
#define WEBSOCKET_KEEP_ALIVE_IDLE       (5)
#define WEBSOCKET_KEEP_ALIVE_INTERVAL   (5)
#define WEBSOCKET_KEEP_ALIVE_COUNT      (3)

#define ESP_WS_CLIENT_MEM_CHECK(TAG, a, action) if (!(a)) {                                         \
        ESP_LOGE(TAG,"%s(%d): %s", __FUNCTION__, __LINE__, "Memory exhausted");                     \
        action;                                                                                     \
        }

#define ESP_WS_CLIENT_ERR_OK_CHECK(TAG, err, action)  { \
        esp_err_t _esp_ws_err_to_check = err;           \
        if (_esp_ws_err_to_check != ESP_OK) {           \
            ESP_LOGE(TAG,"%s(%d): Expected ESP_OK; reported: %d", __FUNCTION__, __LINE__, _esp_ws_err_to_check); \
            action;                                     \
            }                                           \
        }

#define ESP_WS_CLIENT_STATE_CHECK(TAG, a, action) if ((a->state) < WEBSOCKET_STATE_INIT) {                                         \
        ESP_LOGE(TAG,"%s(%d): %s", __FUNCTION__, __LINE__, "Websocket already stop"); \
        action;                                                                                     \
        }

const static int STOPPED_BIT = BIT0;
const static int CLOSE_FRAME_SENT_BIT = BIT1;   // Indicates that a close frame was sent by the client
                                        // and we are waiting for the server to continue with clean close

ESP_EVENT_DEFINE_BASE(WEBSOCKET_EVENTS);

typedef struct {
    int                         task_stack;
    int                         task_prio;
    char                        *uri;
    char                        *host;
    char                        *path;
    char                        *scheme;
    char                        *username;
    char                        *password;
    int                         port;
    bool                        auto_reconnect;
    void                        *user_context;
    int                         network_timeout_ms;
    char                        *subprotocol;
    char                        *user_agent;
    char                        *headers;
    int                         pingpong_timeout_sec;
    size_t                      ping_interval_sec;
} websocket_config_storage_t;

typedef enum {
    WEBSOCKET_STATE_ERROR = -1,
    WEBSOCKET_STATE_UNKNOW = 0,
    WEBSOCKET_STATE_INIT,
    WEBSOCKET_STATE_CONNECTED,
    WEBSOCKET_STATE_WAIT_TIMEOUT,
    WEBSOCKET_STATE_CLOSING,
    WEBSOCKET_STATE_ABORT_PENDING, // only the client task closes a live transport
} websocket_client_state_t;

struct esp_websocket_client {
    esp_event_loop_handle_t     event_handle;
    TaskHandle_t                task_handle;
    esp_transport_list_handle_t transport_list;
    esp_transport_handle_t      transport;
    esp_transport_handle_t      tls_transport;
    websocket_config_storage_t *config;
    _Atomic websocket_client_state_t state;
    uint64_t                    keepalive_tick_ms;
    uint64_t                    reconnect_tick_ms;
    uint64_t                    ping_tick_ms;
    uint64_t                    pingpong_tick_ms;
    int                         wait_timeout_ms;
    int                         auto_reconnect;
    _Atomic bool                run;
    bool                        plain_ws;
    struct esp_websocket_client *next_live;
    unsigned                    senders;
    bool                        wait_for_pong_resp;
    _Atomic bool                ready_to_send;
	uint32_t                    connection_id;
    _Atomic uint32_t            abort_session;
    EventGroupHandle_t          status_bits;
    xSemaphoreHandle            lock;
    char                        *rx_buffer;
    char                        *tx_buffer;
    int                         buffer_size;
    ws_transport_opcodes_t      last_opcode;
    bool                        fragmented;
    bool                        message_end;
    int                         payload_len;
    int                         payload_offset;
    esp_transport_keep_alive_t  keep_alive_cfg;
    struct ifreq                *if_name;
};

// Protect handle lookup before dereferencing a caller's copy of ws_client.
// The transport mutex alone cannot do this: it is released between retries.
static portMUX_TYPE live_lock = portMUX_INITIALIZER_UNLOCKED;
static esp_websocket_client_handle_t live_clients;

static bool ws_pin_sender(esp_websocket_client_handle_t client)
{
    portENTER_CRITICAL(&live_lock);
    esp_websocket_client_handle_t p = live_clients;
    while (p && p != client) {
        p = p->next_live;
    }
    if (p) {
        ++p->senders;
    }
    portEXIT_CRITICAL(&live_lock);
    return p != NULL;
}

uint64_t _tick_get_ms()
{
    return esp_timer_get_time()/1000;
}

static esp_err_t esp_websocket_client_dispatch_event(esp_websocket_client_handle_t client,
        esp_websocket_event_id_t event,
        const char *data,
        int data_len)
{
    esp_err_t err;
    esp_websocket_event_data_t event_data;

    event_data.client = client;
    event_data.connection_id = client->connection_id;
    event_data.user_context = client->config->user_context;
    event_data.data_ptr = data;
    event_data.data_len = data_len;
    event_data.op_code = client->last_opcode;
    event_data.payload_len = client->payload_len;
    event_data.payload_offset = client->payload_offset;
    event_data.message_end = event == WEBSOCKET_EVENT_DATA && client->message_end;

    if ((err = esp_event_post_to(client->event_handle,
                                 WEBSOCKET_EVENTS, event,
                                 &event_data,
                                 sizeof(esp_websocket_event_data_t),
                                 portMAX_DELAY)) != ESP_OK) {
        return err;
    }
    return esp_event_loop_run(client->event_handle, 0);
}

static esp_err_t esp_websocket_client_abort_connection(esp_websocket_client_handle_t client)
{
    ESP_WS_CLIENT_STATE_CHECK(TAG, client, return ESP_FAIL);
    esp_transport_close(client->transport);

    if (client->config->auto_reconnect) {
        client->wait_timeout_ms = WEBSOCKET_RECONNECT_TIMEOUT_MS;
        client->reconnect_tick_ms = _tick_get_ms();
        ESP_LOGI(TAG, "Reconnect after %d ms", client->wait_timeout_ms);
    }
    client->state = WEBSOCKET_STATE_WAIT_TIMEOUT;
    esp_websocket_client_dispatch_event(client, WEBSOCKET_EVENT_DISCONNECTED, NULL, 0);
    return ESP_OK;
}

static esp_err_t esp_websocket_client_set_config(esp_websocket_client_handle_t client, const esp_websocket_client_config_t *config)
{
    websocket_config_storage_t *cfg = client->config;
    cfg->task_prio = config->task_prio;
    if (cfg->task_prio <= 0) {
        cfg->task_prio = WEBSOCKET_TASK_PRIORITY;
    }

    cfg->task_stack = config->task_stack;
    if (cfg->task_stack == 0) {
        cfg->task_stack = WEBSOCKET_TASK_STACK;
    }

    if (config->host) {
        cfg->host = strdup(config->host);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->host, return ESP_ERR_NO_MEM);
    }

    if (config->port) {
        cfg->port = config->port;
    }

    if (config->username) {
        free(cfg->username);
        cfg->username = strdup(config->username);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->username, return ESP_ERR_NO_MEM);
    }

    if (config->password) {
        free(cfg->password);
        cfg->password = strdup(config->password);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->password, return ESP_ERR_NO_MEM);
    }

    if (config->uri) {
        free(cfg->uri);
        cfg->uri = strdup(config->uri);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->uri, return ESP_ERR_NO_MEM);
    }
    if (config->path) {
        free(cfg->path);
        cfg->path = strdup(config->path);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->path, return ESP_ERR_NO_MEM);
    }
    if (config->subprotocol) {
        free(cfg->subprotocol);
        cfg->subprotocol = strdup(config->subprotocol);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->subprotocol, return ESP_ERR_NO_MEM);
    }
    if (config->user_agent) {
        free(cfg->user_agent);
        cfg->user_agent = strdup(config->user_agent);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->user_agent, return ESP_ERR_NO_MEM);
    }
    if (config->headers) {
        free(cfg->headers);
        cfg->headers = strdup(config->headers);
        ESP_WS_CLIENT_MEM_CHECK(TAG, cfg->headers, return ESP_ERR_NO_MEM);
    }

    cfg->network_timeout_ms = WEBSOCKET_NETWORK_TIMEOUT_MS;
    cfg->user_context = config->user_context;
    cfg->auto_reconnect = true;
    if (config->disable_auto_reconnect) {
        cfg->auto_reconnect = false;
    }

    if (config->disable_pingpong_discon){
        cfg->pingpong_timeout_sec = 0;
    } else if (config->pingpong_timeout_sec) {
        cfg->pingpong_timeout_sec = config->pingpong_timeout_sec;
    } else {
        cfg->pingpong_timeout_sec = WEBSOCKET_PINGPONG_TIMEOUT_SEC;
    }

    if (config->ping_interval_sec == 0) {
        cfg->ping_interval_sec = WEBSOCKET_PING_INTERVAL_SEC;
    } else {
        cfg->ping_interval_sec = config->ping_interval_sec;
    }

    return ESP_OK;
}

static esp_err_t esp_websocket_client_destroy_config(esp_websocket_client_handle_t client)
{
    if (client == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    websocket_config_storage_t *cfg = client->config;
    if (client->config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    free(cfg->host);
    free(cfg->uri);
    free(cfg->path);
    free(cfg->scheme);
    free(cfg->username);
    free(cfg->password);
    free(cfg->subprotocol);
    free(cfg->user_agent);
    free(cfg->headers);
    memset(cfg, 0, sizeof(websocket_config_storage_t));
    free(client->config);
    client->config = NULL;
    return ESP_OK;
}

static esp_err_t set_websocket_transport_optional_settings(esp_websocket_client_handle_t client, const char *scheme)
{
    esp_transport_handle_t trans = esp_transport_list_get_transport(client->transport_list, scheme);
    if (trans) {
        const esp_transport_ws_config_t config = {
                .ws_path = client->config->path,
                .sub_protocol = client->config->subprotocol,
                .user_agent = client->config->user_agent,
                .headers = client->config->headers,
                .propagate_control_frames = true
        };
        return esp_transport_ws_set_config(trans, &config);
    }
    return ESP_ERR_INVALID_ARG;
}

esp_websocket_client_handle_t esp_websocket_client_init(const esp_websocket_client_config_t *config)
{
    esp_websocket_client_handle_t client = calloc(1, sizeof(struct esp_websocket_client));
    ESP_WS_CLIENT_MEM_CHECK(TAG, client, return NULL);

    esp_event_loop_args_t event_args = {
        .queue_size = WEBSOCKET_EVENT_QUEUE_SIZE,
        .task_name = NULL // no task will be created
    };

    if (esp_event_loop_create(&event_args, &client->event_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Error create event handler for websocket client");
        free(client);
        return NULL;
    }

    if (config->keep_alive_enable == true) {
        client->keep_alive_cfg.keep_alive_enable = true;
        client->keep_alive_cfg.keep_alive_idle = (config->keep_alive_idle == 0) ? WEBSOCKET_KEEP_ALIVE_IDLE : config->keep_alive_idle;
        client->keep_alive_cfg.keep_alive_interval = (config->keep_alive_interval == 0) ? WEBSOCKET_KEEP_ALIVE_INTERVAL : config->keep_alive_interval;
        client->keep_alive_cfg.keep_alive_count =  (config->keep_alive_count == 0) ? WEBSOCKET_KEEP_ALIVE_COUNT : config->keep_alive_count;
    }

    if (config->if_name) {
        client->if_name = calloc(1, sizeof(struct ifreq) + 1);
        ESP_WS_CLIENT_MEM_CHECK(TAG, client->if_name, goto _websocket_init_fail);
        memcpy(client->if_name, config->if_name, sizeof(struct ifreq));
    }

    client->lock = xSemaphoreCreateRecursiveMutex();
    ESP_WS_CLIENT_MEM_CHECK(TAG, client->lock, goto _websocket_init_fail);

    client->config = calloc(1, sizeof(websocket_config_storage_t));
    ESP_WS_CLIENT_MEM_CHECK(TAG, client->config, goto _websocket_init_fail);

    client->transport_list = esp_transport_list_init();
    ESP_WS_CLIENT_MEM_CHECK(TAG, client->transport_list, goto _websocket_init_fail);

    esp_transport_handle_t tcp = esp_transport_tcp_init();
    ESP_WS_CLIENT_MEM_CHECK(TAG, tcp, goto _websocket_init_fail);

    esp_transport_set_default_port(tcp, WEBSOCKET_TCP_DEFAULT_PORT);
    esp_transport_list_add(client->transport_list, tcp, "_tcp"); // need to save to transport list, for cleanup
    esp_transport_tcp_set_keep_alive(tcp, &client->keep_alive_cfg);
    esp_transport_tcp_set_interface_name(tcp, client->if_name);

    esp_transport_handle_t ws = esp_transport_ws_init(tcp);
    ESP_WS_CLIENT_MEM_CHECK(TAG, ws, goto _websocket_init_fail);

    esp_transport_set_default_port(ws, WEBSOCKET_TCP_DEFAULT_PORT);
    esp_transport_list_add(client->transport_list, ws, "ws");
    if (config->transport == WEBSOCKET_TRANSPORT_OVER_TCP) {
        asprintf(&client->config->scheme, "ws");
        ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->scheme, goto _websocket_init_fail);
    }

    esp_transport_handle_t ssl = esp_transport_ssl_init();
    ESP_WS_CLIENT_MEM_CHECK(TAG, ssl, goto _websocket_init_fail);

    esp_transport_set_default_port(ssl, WEBSOCKET_SSL_DEFAULT_PORT);
    esp_transport_list_add(client->transport_list, ssl, "_ssl"); // need to save to transport list, for cleanup
    client->tls_transport = ssl; // borrowed, owned by transport_list
    if (config->use_global_ca_store == true) {
        esp_transport_ssl_enable_global_ca_store(ssl);
    } else if (config->cert_pem) {
        if (!config->cert_len) {
            esp_transport_ssl_set_cert_data(ssl, config->cert_pem, strlen(config->cert_pem));
        } else {
            esp_transport_ssl_set_cert_data_der(ssl, config->cert_pem, config->cert_len);
        }
    }
    if (config->client_cert) {
        if (!config->client_cert_len) {
            esp_transport_ssl_set_client_cert_data(ssl, config->client_cert, strlen(config->client_cert));
        } else {
            esp_transport_ssl_set_client_cert_data_der(ssl, config->client_cert, config->client_cert_len);
        }
    }
    if (config->client_key) {
        if (!config->client_key_len) {
            esp_transport_ssl_set_client_key_data(ssl, config->client_key, strlen(config->client_key));
        } else {
            esp_transport_ssl_set_client_key_data_der(ssl, config->client_key, config->client_key_len);
        }
    }
    if (config->skip_cert_common_name_check) {
        esp_transport_ssl_skip_common_name_check(ssl);
    }

    esp_transport_handle_t wss = esp_transport_ws_init(ssl);
    ESP_WS_CLIENT_MEM_CHECK(TAG, wss, goto _websocket_init_fail);

    esp_transport_set_default_port(wss, WEBSOCKET_SSL_DEFAULT_PORT);

    esp_transport_list_add(client->transport_list, wss, "wss");
    if (config->transport == WEBSOCKET_TRANSPORT_OVER_SSL) {
        asprintf(&client->config->scheme, "wss");
        ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->scheme, goto _websocket_init_fail);
    }

    if (config->uri) {
        if (esp_websocket_client_set_uri(client, config->uri) != ESP_OK) {
            ESP_LOGE(TAG, "Invalid uri");
            goto _websocket_init_fail;
        }
    }

    if (esp_websocket_client_set_config(client, config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set the configuration");
        goto _websocket_init_fail;
    }

    if (client->config->scheme == NULL) {
        asprintf(&client->config->scheme, "ws");
        ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->scheme, goto _websocket_init_fail);
    }

    ESP_WS_CLIENT_ERR_OK_CHECK(TAG, set_websocket_transport_optional_settings(client, "ws"), goto _websocket_init_fail;)
    ESP_WS_CLIENT_ERR_OK_CHECK(TAG, set_websocket_transport_optional_settings(client, "wss"), goto _websocket_init_fail;)

    client->keepalive_tick_ms = _tick_get_ms();
    client->reconnect_tick_ms = _tick_get_ms();
    client->ping_tick_ms = _tick_get_ms();
    client->wait_for_pong_resp = false;
    client->ready_to_send = false;

    int buffer_size = config->buffer_size;
    if (buffer_size <= 0) {
        buffer_size = WEBSOCKET_BUFFER_SIZE_BYTE;
    }
    client->rx_buffer = malloc(buffer_size);
    ESP_WS_CLIENT_MEM_CHECK(TAG, client->rx_buffer, {
        goto _websocket_init_fail;
    });
    client->tx_buffer = malloc(buffer_size);
    ESP_WS_CLIENT_MEM_CHECK(TAG, client->tx_buffer, {
        goto _websocket_init_fail;
    });
    client->status_bits = xEventGroupCreate();
    ESP_WS_CLIENT_MEM_CHECK(TAG, client->status_bits, {
        goto _websocket_init_fail;
    });

    client->buffer_size = buffer_size;
    portENTER_CRITICAL(&live_lock);
    client->next_live = live_clients;
    live_clients = client;
    portEXIT_CRITICAL(&live_lock);
    return client;

_websocket_init_fail:
    esp_websocket_client_destroy(client);
    return NULL;
}

esp_err_t esp_websocket_client_destroy(esp_websocket_client_handle_t client)
{
    if (client == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (client->task_handle && client->task_handle == xTaskGetCurrentTaskHandle() &&
        !(xEventGroupGetBits(client->status_bits) & STOPPED_BIT)) {
        return ESP_ERR_INVALID_STATE;
    }

    portENTER_CRITICAL(&live_lock);
    esp_websocket_client_handle_t *link = &live_clients;
    while (*link && *link != client) {
        link = &(*link)->next_live;
    }
    if (*link) {
        *link = client->next_live;
    }
    portEXIT_CRITICAL(&live_lock);

    client->run = false;
    if (client->task_handle) {
        xEventGroupWaitBits(client->status_bits, STOPPED_BIT, false, true, portMAX_DELAY);
    }
    for (;;) {
        portENTER_CRITICAL(&live_lock);
        const unsigned pending = client->senders;
        portEXIT_CRITICAL(&live_lock);
        if (!pending) {
            break;
        }
        vTaskDelay(1);
    }
    if (client->event_handle) {
        esp_event_loop_delete(client->event_handle);
    }
    if (client->if_name) {
        free(client->if_name);
    }
    esp_websocket_client_destroy_config(client);
    esp_transport_list_destroy(client->transport_list);
    if (client->lock) {
        vQueueDelete(client->lock);
    }
    free(client->tx_buffer);
    free(client->rx_buffer);
    if (client->status_bits) {
        vEventGroupDelete(client->status_bits);
    }
    free(client);
    client = NULL;
    return ESP_OK;
}

esp_err_t esp_websocket_client_set_uri(esp_websocket_client_handle_t client, const char *uri)
{
    if (client == NULL || uri == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    struct http_parser_url puri;
    http_parser_url_init(&puri);
    int parser_status = http_parser_parse_url(uri, strlen(uri), 0, &puri);
    if (parser_status != 0) {
        ESP_LOGE(TAG, "Error parse uri = %s", uri);
        return ESP_FAIL;
    }
    if (puri.field_data[UF_SCHEMA].len) {
        free(client->config->scheme);
        asprintf(&client->config->scheme, "%.*s", puri.field_data[UF_SCHEMA].len, uri + puri.field_data[UF_SCHEMA].off);
        ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->scheme, return ESP_ERR_NO_MEM);
    }

    if (puri.field_data[UF_HOST].len) {
        free(client->config->host);
        asprintf(&client->config->host, "%.*s", puri.field_data[UF_HOST].len, uri + puri.field_data[UF_HOST].off);
        ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->host, return ESP_ERR_NO_MEM);
    }


    if (puri.field_data[UF_PATH].len || puri.field_data[UF_QUERY].len) {
        free(client->config->path);
        if (puri.field_data[UF_QUERY].len == 0) {
            asprintf(&client->config->path, "%.*s", puri.field_data[UF_PATH].len, uri + puri.field_data[UF_PATH].off);
        } else if (puri.field_data[UF_PATH].len == 0)  {
            asprintf(&client->config->path, "/?%.*s", puri.field_data[UF_QUERY].len, uri + puri.field_data[UF_QUERY].off);
        } else {
            asprintf(&client->config->path, "%.*s?%.*s", puri.field_data[UF_PATH].len, uri + puri.field_data[UF_PATH].off,
                    puri.field_data[UF_QUERY].len, uri + puri.field_data[UF_QUERY].off);
        }
        ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->path, return ESP_ERR_NO_MEM);
    }
    if (puri.field_data[UF_PORT].off) {
        client->config->port = strtol((const char*)(uri + puri.field_data[UF_PORT].off), NULL, 10);
    }

    if (puri.field_data[UF_USERINFO].len) {
        char *user_info = NULL;
        asprintf(&user_info, "%.*s", puri.field_data[UF_USERINFO].len, uri + puri.field_data[UF_USERINFO].off);
        if (user_info) {
            char *pass = strchr(user_info, ':');
            if (pass) {
                pass[0] = 0; //terminal username
                pass ++;
                free(client->config->password);
                client->config->password = strdup(pass);
                ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->password, return ESP_ERR_NO_MEM);
            }
            free(client->config->username);
            client->config->username = strdup(user_info);
            ESP_WS_CLIENT_MEM_CHECK(TAG, client->config->username, return ESP_ERR_NO_MEM);
            free(user_info);
        } else {
            return ESP_ERR_NO_MEM;
        }
    }
    return ESP_OK;
}

// RFC 6455 client frames. The caller owns client->lock. Never write directly
// to the socket of a TLS transport. Reserve up to eight bytes in tx_buffer.
#define WS_TX_POLL_MS       20
#define WS_TX_YIELD_MS       1

typedef enum {
    WS_FRAME_DONE,
    WS_FRAME_BUSY,  // no bytes of this message were accepted
    WS_FRAME_FAILED
} ws_frame_result_t;

// The WS upgrade used this same TLS stream. Submit header, mask and
// payload together. A TLS WANT result can leave ciphertext pending even
// before the first plaintext byte is acknowledged. Retry the identical
// buffer under the lock until the write completes or the session fails.
static ws_frame_result_t ws_tls_write_frame(esp_websocket_client_handle_t client,
    const char *frame, int total, uint64_t deadline_ms, bool allow_busy)
{
    int pos = 0;
    while (client->run) {
        const uint64_t now = _tick_get_ms();
        const int wait_ms = now < deadline_ms ?
            (int)MIN(deadline_ms - now, (uint64_t)WS_TX_POLL_MS) : 0;
        const int n = esp_transport_write(client->tls_transport, frame + pos,
                                          total - pos, wait_ms);
        if (n > 0) {
            pos += n;
            if (pos == total) {
                return WS_FRAME_DONE;
            }
        } else if (n == 0 && allow_busy) {
            // The transport's readiness poll timed out before any write.
            return WS_FRAME_BUSY;
        } else if (n != 0 && n != ESP_TLS_ERR_SSL_WANT_WRITE &&
                   n != ESP_TLS_ERR_SSL_WANT_READ) {
            ESP_LOGE(TAG, "WSS write failed: ret=%d, offset=%d/%d", n, pos, total);
            return WS_FRAME_FAILED;
        }
        allow_busy = false;
        if (n <= 0 && _tick_get_ms() == now) {
            vTaskDelay(1);
        }
        if (_tick_get_ms() >= deadline_ms) {
            break;
        }
    }
    return WS_FRAME_FAILED;
}

static ws_frame_result_t ws_write_frames(esp_websocket_client_handle_t client,
        uint8_t opcode, const uint8_t *data, int len, uint64_t deadline_ms, bool allow_busy)
{
    const int fd = esp_transport_get_socket(client->transport);
    if (fd < 0 || client->buffer_size <= 8 ||
        ((opcode & 0x08) && (len > 125 || len > client->buffer_size - 8))) {
        return WS_FRAME_FAILED;
    }

    uint8_t *frame = (uint8_t *)client->tx_buffer;
    const int capacity = MIN(client->buffer_size - 8, 65535);
    int offset = 0;
    do {
        const int size = MIN(len - offset, capacity);
        const int header = size <= 125 ? 6 : 8;
        const int total = header + size;
        frame[0] = offset == 0 ? opcode : WS_TRANSPORT_OPCODES_CONT;
        if (offset + size == len) {
            frame[0] |= WS_TRANSPORT_OPCODES_FIN;
        }
        frame[1] = 0x80 | (size <= 125 ? size : 126);
        if (size > 125) {
            frame[2] = (uint8_t)(size >> 8);
            frame[3] = (uint8_t)size;
        }

        uint8_t *mask = frame + header - 4;
        if (getrandom(mask, 4, 0) != 4) {
            return WS_FRAME_FAILED;
        }
        for (int i = 0; i < size; ++i) {
            frame[header + i] = data[offset + i] ^ mask[i & 3];
        }

        // Once any bytes have gone out, keep the same mask and exclusive
        // access until FIN. A PONG or another writer must not splice bytes
        // into a partial frame. Abort on failure rather than replaying it.
        if (!client->plain_ws) {
            const ws_frame_result_t result = ws_tls_write_frame(client,
                (const char *)frame, total, deadline_ms, allow_busy && offset == 0);
            if (result != WS_FRAME_DONE) {
                return result;
            }
            offset += size;
            continue;
        }
        int pos = 0;
        while (pos < total) {
            if (!client->run || ((offset || pos) && _tick_get_ms() >= deadline_ms)) {
                return WS_FRAME_FAILED;
            }
            const int n = send(fd, frame + pos, total - pos, MSG_DONTWAIT);
            if (n > 0) {
                pos += n;
                continue;
            }
            const int err = errno;
            if (n == 0 || (err != EAGAIN && err != EWOULDBLOCK &&
                           err != EINTR && err != ENOMEM && err != ENOBUFS)) {
                ESP_LOGE(TAG, "WS socket write failed: n=%d errno=%d", n, err);
                return WS_FRAME_FAILED;
            }
            if (allow_busy && offset == 0 && pos == 0) {
                return WS_FRAME_BUSY;
            }
            const uint64_t now = _tick_get_ms();
            if (now >= deadline_ms) {
                return WS_FRAME_FAILED;
            }
            const int wait_ms = (int)MIN(deadline_ms - now, (uint64_t)WS_TX_POLL_MS);
            if (esp_transport_poll_write(client->transport, wait_ms) < 0 && errno != EINTR) {
                return WS_FRAME_FAILED;
            }
            if (_tick_get_ms() == now) {
                vTaskDelay(1);
            }
        }
        offset += size;
    } while (offset < len);
    return WS_FRAME_DONE;
}

// Called from the receive task with the same lock as application writes.
static bool ws_send_control(esp_websocket_client_handle_t client, uint8_t opcode,
                            const char *data, int len)
{
    const int wait_ms = client->config->network_timeout_ms;
    return ws_write_frames(client, opcode, (const uint8_t *)data, len,
                           _tick_get_ms() + wait_ms, false) == WS_FRAME_DONE;
}

static esp_err_t esp_websocket_client_recv(esp_websocket_client_handle_t client)
{
    client->payload_offset = 0;
    do {
        int rlen = esp_transport_read(client->transport, client->rx_buffer, client->buffer_size, client->config->network_timeout_ms);
        if (rlen < 0) {
            ESP_LOGE(TAG, "Error read data");
            return ESP_FAIL;
        }
        client->payload_len = esp_transport_ws_get_read_payload_len(client->transport);
        client->last_opcode = esp_transport_ws_get_read_opcode(client->transport);

        if (rlen == 0 && client->last_opcode == WS_TRANSPORT_OPCODES_NONE ) {
            ESP_LOGV(TAG, "esp_transport_read timeouts");
            return ESP_OK;
        }

        // payload_offset counts reads within one frame. FIN ends a message
        // only after its last read. Interleaved control frames leave it intact.
        const ws_transport_opcodes_t op = client->last_opcode;
        const bool continuation = op == WS_TRANSPORT_OPCODES_CONT;
        const bool data_frame = continuation || op == WS_TRANSPORT_OPCODES_TEXT ||
                                op == WS_TRANSPORT_OPCODES_BINARY;
        if (client->payload_len < client->payload_offset ||
                rlen > client->payload_len - client->payload_offset ||
                (rlen == 0 && client->payload_len != 0)) {
            return ESP_FAIL;
        }
        client->message_end = false;
        if (data_frame) {
            if (client->payload_offset == 0 && continuation != client->fragmented) {
                ESP_LOGE(TAG, "Invalid WebSocket continuation sequence");
                return ESP_FAIL;
            }
            if (client->payload_offset + rlen == client->payload_len) {
                client->message_end = esp_transport_ws_get_fin_flag(client->transport);
                client->fragmented = !client->message_end;
            }
        }

        xSemaphoreGiveRecursive(client->lock);

        const esp_err_t dispatched = esp_websocket_client_dispatch_event(
                client, WEBSOCKET_EVENT_DATA, client->rx_buffer, rlen);

        if (xSemaphoreTakeRecursive(client->lock, portMAX_DELAY) != pdPASS) {
            ESP_LOGE(TAG, "Failed to acquire client lock, canceling recv()");
            return ESP_FAIL;
        }

		if (!client->run || client->state != WEBSOCKET_STATE_CONNECTED) {
			return ESP_OK;
		}
        if (dispatched != ESP_OK) {
            return ESP_FAIL;
        }
        client->payload_offset += rlen;
    } while (client->payload_offset < client->payload_len);

    // if a PING message received -> send out the PONG, this will not work for PING messages with payload longer than buffer len
    if (client->last_opcode == WS_TRANSPORT_OPCODES_PING) {
        const char *data = (client->payload_len == 0) ? NULL : client->rx_buffer;
        ESP_LOGW(TAG, "Sending PONG with payload len=%d", client->payload_len);
        if (client->payload_len > client->buffer_size || client->payload_len > 125 ||
            !ws_send_control(client, WS_TRANSPORT_OPCODES_PONG, data, client->payload_len)) {
            return ESP_FAIL;
        }
    } else if (client->last_opcode == WS_TRANSPORT_OPCODES_PONG) {
        client->wait_for_pong_resp = false;
    } else if (client->last_opcode == WS_TRANSPORT_OPCODES_CLOSE) {
        ESP_LOGW(TAG, "Received close frame");
        client->state = WEBSOCKET_STATE_CLOSING;
    }

    return ESP_OK;
}

static int esp_websocket_client_send_with_opcode(esp_websocket_client_handle_t client, ws_transport_opcodes_t opcode, const uint8_t *data, int len, TickType_t timeout);

static int esp_websocket_client_send_close(esp_websocket_client_handle_t client, int code, const char *additional_data, int total_len, TickType_t timeout);

static void esp_websocket_client_task(void *pv)
{
    const int lock_timeout = portMAX_DELAY;
    esp_websocket_client_handle_t client = (esp_websocket_client_handle_t) pv;

    //get transport by scheme
    client->transport = esp_transport_list_get_transport(client->transport_list, client->config->scheme);

    if (client->transport == NULL) {
        ESP_LOGE(TAG, "There are no transports valid, stop websocket client");
        client->run = false;
        xEventGroupSetBits(client->status_bits, STOPPED_BIT);
        vTaskDelete(NULL);
        return;
    }
    // Test the actual selected transport, never infer TLS from a port number.
    client->plain_ws = client->transport == esp_transport_list_get_transport(client->transport_list, "ws");
    //default port
    if (client->config->port == 0) {
        client->config->port = esp_transport_get_default_port(client->transport);
    }

    client->state = WEBSOCKET_STATE_INIT;
    int read_select = 0;
    while (client->run) {
        if (client->ready_to_send) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        if (xSemaphoreTakeRecursive(client->lock, lock_timeout) != pdPASS) {
            ESP_LOGE(TAG, "Failed to acquire client lock, exiting the task...");
            break;
        }

        if (client->state == WEBSOCKET_STATE_CONNECTED &&
                client->abort_session == client->connection_id) {
            client->state = WEBSOCKET_STATE_ABORT_PENDING;
        }
        switch ((int)client->state) {
            case WEBSOCKET_STATE_INIT:
                if (esp_transport_connect(client->transport,
                                          client->config->host,
                                          client->config->port,
                                          client->config->network_timeout_ms) < 0) {
                    ESP_LOGE(TAG, "Error transport connect");
                    esp_websocket_client_abort_connection(client);
                    break;
                }
                ESP_LOGW(TAG, "Transport connected to %s://%s:%d/%s", client->config->scheme, client->config->host, client->config->port, client->config->path);

				xEventGroupClearBits(client->status_bits, CLOSE_FRAME_SENT_BIT);
                // Unique even if a destroyed client address is reused.
                static _Atomic uint32_t next_session;
                do {
                    client->connection_id = ++next_session;
                } while (!client->connection_id);
                client->abort_session = 0;
                client->fragmented = false;
                client->message_end = false;
                client->state = WEBSOCKET_STATE_CONNECTED;
                client->wait_for_pong_resp = false;
                client->ping_tick_ms = _tick_get_ms();
                esp_websocket_client_dispatch_event(client, WEBSOCKET_EVENT_CONNECTED, NULL, 0);

                int sock = esp_transport_get_socket(client->transport);
                if (sock >= 0) {
                    int nodelay = 1;
                    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                }

                break;
            case WEBSOCKET_STATE_CONNECTED:
                if (read_select < 0) {
                    ESP_LOGE(TAG, "WS socket read select failed");
                    esp_websocket_client_abort_connection(client);
                    break;
                }
                if ((CLOSE_FRAME_SENT_BIT & xEventGroupGetBits(client->status_bits)) == 0) { // only send and check for PING
                                                                                                          // if closing hasn't been initiated
                    if (_tick_get_ms() - client->ping_tick_ms > client->config->ping_interval_sec*1000) {
                        client->ping_tick_ms = _tick_get_ms();
                        ESP_LOGW(TAG, "Sending PING...");
                        if (!ws_send_control(client, WS_TRANSPORT_OPCODES_PING, NULL, 0)) {
                            esp_websocket_client_abort_connection(client);
                            break;
                        }

                        if (!client->wait_for_pong_resp && client->config->pingpong_timeout_sec) {
                            client->pingpong_tick_ms = _tick_get_ms();
                            client->wait_for_pong_resp = true;
                        }
                    }

                    if ( _tick_get_ms() - client->pingpong_tick_ms > client->config->pingpong_timeout_sec*1000 ) {
                        if (client->wait_for_pong_resp) {
                            ESP_LOGE(TAG, "Error, no PONG received for more than %d seconds after PING", client->config->pingpong_timeout_sec);
                            esp_websocket_client_abort_connection(client);
                            break;
                        }
                    }
                }

                if (read_select == 0) {
                    ESP_LOGV(TAG, "Read poll timeout: skipping esp_transport_read()...");
                    break;
                }
                client->ping_tick_ms = _tick_get_ms();

                if (esp_websocket_client_recv(client) == ESP_FAIL) {
                    ESP_LOGE(TAG, "Error receive data");
                    esp_websocket_client_abort_connection(client);
                    break;
                }
                break;
            case WEBSOCKET_STATE_ABORT_PENDING:
                esp_websocket_client_abort_connection(client);
                break;
            case WEBSOCKET_STATE_WAIT_TIMEOUT:

                if (!client->config->auto_reconnect) {
                    client->run = false;
                    break;
                }
                if (_tick_get_ms() - client->reconnect_tick_ms > client->wait_timeout_ms) {
                    client->state = WEBSOCKET_STATE_INIT;
                    client->reconnect_tick_ms = _tick_get_ms();
                    ESP_LOGW(TAG, "Reconnecting...");
                }
                break;
            case WEBSOCKET_STATE_CLOSING:
                // if closing not initiated by the client echo the close message back
                if ((CLOSE_FRAME_SENT_BIT & xEventGroupGetBits(client->status_bits)) == 0) {
                    ESP_LOGW(TAG, "Closing initiated by the server, sending close frame");
                    if (!ws_send_control(client, WS_TRANSPORT_OPCODES_CLOSE, NULL, 0)) {
                        esp_websocket_client_abort_connection(client);
                        break;
                    }
                    xEventGroupSetBits(client->status_bits, CLOSE_FRAME_SENT_BIT);
                }
                break;
            default:
                ESP_LOGI(TAG, "Client run iteration in a default state: %d", client->state);
                break;
        }

        // poll_read also looks into the WS and TLS receive buffers. Only
        // wait on the descriptor outside the lock, never on a TLS object.
        int fd = -1;
        if (client->state == WEBSOCKET_STATE_CONNECTED) {
            read_select = esp_transport_poll_read(client->transport, 0);
            if (read_select == 0) {
                fd = esp_transport_get_socket(client->transport);
            }
            if (read_select < 0 || (read_select == 0 && fd < 0)) {
                esp_websocket_client_abort_connection(client);
            }
        }
        const websocket_client_state_t state = client->state;
        xSemaphoreGiveRecursive(client->lock);

        if (state == WEBSOCKET_STATE_CONNECTED && fd >= 0) {
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(fd, &rfds);
            // Bound the delay before noticing an abort requested by TX.
            struct timeval tv = { .tv_usec = 100000 };
            read_select = select(fd + 1, &rfds, NULL, NULL, &tv);
            if (read_select < 0 && errno == EINTR) {
                read_select = 0;
            }
        } else if (state == WEBSOCKET_STATE_WAIT_TIMEOUT) {
            // waiting for reconnecting...
            vTaskDelay((client->wait_timeout_ms / 2 + 10) / portTICK_RATE_MS);
        } else if (state == WEBSOCKET_STATE_CLOSING &&
                  (CLOSE_FRAME_SENT_BIT & xEventGroupGetBits(client->status_bits))) {
            ESP_LOGW(TAG, " Waiting for TCP connection to be closed by the server");
            int ret = esp_transport_ws_poll_connection_closed(client->transport, 1000);
            if (ret < 0) {
                ESP_LOGW(TAG, "Connection terminated while waiting for clean TCP close");
            }

            if (client->config->auto_reconnect) {
                esp_websocket_client_abort_connection(client);
            } else {
                client->run = false;
                client->state = WEBSOCKET_STATE_UNKNOW;
                esp_websocket_client_dispatch_event(client, WEBSOCKET_EVENT_CLOSED, NULL, 0);
                break;
            }
        }
    }

    ESP_LOGW(TAG, "exiting task..");

    xSemaphoreTakeRecursive(client->lock, portMAX_DELAY);
    if (client->state != WEBSOCKET_STATE_WAIT_TIMEOUT) {
        esp_transport_close(client->transport);
    }
    client->state = WEBSOCKET_STATE_UNKNOW;
    client->run = false;
    xSemaphoreGiveRecursive(client->lock);

    xEventGroupSetBits(client->status_bits, STOPPED_BIT);

    vTaskDelete(NULL);
}

esp_err_t esp_websocket_client_start(esp_websocket_client_handle_t client)
{
    if (client == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (client->run || client->state >= WEBSOCKET_STATE_INIT) {
        ESP_LOGE(TAG, "The client has started");
        return ESP_FAIL;
    }
    xEventGroupClearBits(client->status_bits, STOPPED_BIT | CLOSE_FRAME_SENT_BIT);
    client->run = true;
    if (xTaskCreate(esp_websocket_client_task, "websocket_task", client->config->task_stack, client, client->config->task_prio, &client->task_handle) != pdTRUE) {
        client->run = false;
        client->task_handle = NULL;
        ESP_LOGE(TAG, "Error create websocket task");
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t esp_websocket_client_stop(esp_websocket_client_handle_t client)
{
    if (client == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!client->run) {
        ESP_LOGW(TAG, "Client was not started");
        return ESP_FAIL;
    }

    /* A running client cannot be stopped from the websocket task/event handler */
    TaskHandle_t running_task = xTaskGetCurrentTaskHandle();
    if (running_task == client->task_handle) {
        ESP_LOGE(TAG, "Client cannot be stopped from websocket task");
        return ESP_FAIL;
    }


    client->run = false;
    xEventGroupWaitBits(client->status_bits, STOPPED_BIT, false, true, portMAX_DELAY);
    client->state = WEBSOCKET_STATE_UNKNOW;
    return ESP_OK;
}

static int esp_websocket_client_send_close(esp_websocket_client_handle_t client, int code, const char *additional_data, int total_len, TickType_t timeout)
{
    uint8_t *close_status_data = NULL;
    // RFC6455#section-5.5.1: The Close frame MAY contain a body (indicated by total_len >= 2)
    if (total_len >= 2) {
        close_status_data = calloc(1, total_len);
        ESP_WS_CLIENT_MEM_CHECK(TAG, close_status_data, return -1);
        // RFC6455#section-5.5.1: The first two bytes of the body MUST be a 2-byte representing a status
        uint16_t *code_network_order = (uint16_t *) close_status_data;
        *code_network_order = htons(code);
        memcpy(close_status_data + 2, additional_data, total_len - 2);
    }
    int ret = esp_websocket_client_send_with_opcode(client, WS_TRANSPORT_OPCODES_CLOSE, close_status_data, total_len, timeout);
    free(close_status_data);
    return ret;
}


static esp_err_t esp_websocket_client_close_with_optional_body(esp_websocket_client_handle_t client, bool send_body, int code, const char *data, int len, TickType_t timeout)
{
    if (client == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!client->run) {
        ESP_LOGW(TAG, "Client was not started");
        return ESP_FAIL;
    }

    /* A running client cannot be stopped from the websocket task/event handler */
    TaskHandle_t running_task = xTaskGetCurrentTaskHandle();
    if (running_task == client->task_handle) {
        ESP_LOGE(TAG, "Client cannot be stopped from websocket task");
        return ESP_FAIL;
    }

    if (send_body) {
        esp_websocket_client_send_close(client, code, data, len + 2, timeout); // len + 2 -> always sending the code
    } else {
        esp_websocket_client_send_close(client, 0, NULL, 0, timeout); // only opcode frame
    }

    // Set closing bit to prevent from sending PING frames while connected
    xEventGroupSetBits(client->status_bits, CLOSE_FRAME_SENT_BIT);

    if (STOPPED_BIT & xEventGroupWaitBits(client->status_bits, STOPPED_BIT, false, true, timeout)) {
        return ESP_OK;
    }

    // If could not close gracefully within timeout, stop the client and disconnect
    client->run = false;
    xEventGroupWaitBits(client->status_bits, STOPPED_BIT, false, true, portMAX_DELAY);
    client->state = WEBSOCKET_STATE_UNKNOW;
    return ESP_OK;
}

esp_err_t esp_websocket_client_close_with_code(esp_websocket_client_handle_t client, int code, const char *data, int len, TickType_t timeout)
{
    return esp_websocket_client_close_with_optional_body(client, true, code, data, len, timeout);
}

esp_err_t esp_websocket_client_close(esp_websocket_client_handle_t client, TickType_t timeout)
{
    return esp_websocket_client_close_with_optional_body(client, false, 0, NULL, 0, timeout);
}

int esp_websocket_client_send_text(esp_websocket_client_handle_t client, const char *data, int len, TickType_t timeout)
{
    return esp_websocket_client_send_with_opcode(client, WS_TRANSPORT_OPCODES_TEXT, (const uint8_t *)data, len, timeout);
}

int esp_websocket_client_send(esp_websocket_client_handle_t client, const char *data, int len, TickType_t timeout)
{
    return esp_websocket_client_send_with_opcode(client, WS_TRANSPORT_OPCODES_BINARY, (const uint8_t *)data, len, timeout);
}

int esp_websocket_client_send_bin(esp_websocket_client_handle_t client, const char *data, int len, TickType_t timeout)
{
    return esp_websocket_client_send_with_opcode(client, WS_TRANSPORT_OPCODES_BINARY, (const uint8_t *)data, len, timeout);
}

#define WS_TX_NOT_STARTED (-2)

static int ws_send_pinned(esp_websocket_client_handle_t client, ws_transport_opcodes_t opcode, const uint8_t *data, int len, TickType_t timeout, uint32_t session)
{
    if (client == NULL || len < 0 ||
        (len > 0 && data == NULL) ||
        (opcode != WS_TRANSPORT_OPCODES_CLOSE && len == 0)) {
        return ESP_FAIL;
    }

    const bool infinite = (timeout == portMAX_DELAY);
    const uint64_t start_ms = _tick_get_ms();

    const uint64_t timeout_ms = infinite
        ? UINT64_MAX
        : (uint64_t)timeout * portTICK_PERIOD_MS;

    uint32_t connection_id = 0;
    bool first_attempt = true;

    int ret = ESP_FAIL;

    const uint64_t deadline_ms = infinite ? UINT64_MAX : start_ms + timeout_ms;
    bool retry = false;
    while (true) {
        const uint64_t elapsed = _tick_get_ms() - start_ms;

        if (!first_attempt && !infinite && elapsed >= timeout_ms) {
            ESP_LOGE(TAG, "WS TX readiness timeout");
            return session ? WS_TX_NOT_STARTED : ESP_FAIL;
        }

        TickType_t lock_wait = portMAX_DELAY;

        if (!infinite) {
            const uint64_t remaining =
                elapsed < timeout_ms ? timeout_ms - elapsed : 0;

            lock_wait = (TickType_t)(
                remaining / portTICK_PERIOD_MS);
        }

        client->ready_to_send = true;

        if (xSemaphoreTakeRecursive(client->lock,
                                    lock_wait) != pdPASS) {
            client->ready_to_send = false;
            ESP_LOGE(TAG, "WS TX lock timeout");
            return session ? WS_TX_NOT_STARTED : ESP_FAIL;
        }

        client->ready_to_send = false;

        if (!client->run ||
            !esp_websocket_client_is_connected(client)) {
            goto unlock_and_return;
        }

        if (session && (client->connection_id != session || client->abort_session == session)) {
            goto unlock_and_return;
        }
        if (first_attempt) {
            connection_id = client->connection_id;
            first_attempt = false;
        } else if (connection_id != client->connection_id) {
            ESP_LOGW(TAG, "WS connection changed");
            goto unlock_and_return;
        }

        const uint64_t used = _tick_get_ms() - start_ms;

        int poll_ms = WS_TX_POLL_MS;

        if (!infinite) {
            if (timeout != 0 && used >= timeout_ms) {
                ESP_LOGW(TAG, "WS TX readiness timeout");
                ret = session ? WS_TX_NOT_STARTED : ESP_FAIL;
                goto unlock_and_return;
            }

            const uint64_t remain =
                used < timeout_ms ? timeout_ms - used : 0;

            if (remain < WS_TX_POLL_MS) {
                poll_ms = (int)remain;
            }
        }

        if (opcode != WS_TRANSPORT_OPCODES_CLOSE &&
            (xEventGroupGetBits(client->status_bits) & CLOSE_FRAME_SENT_BIT)) {
            goto unlock_and_return;
        }

        // Fast path: try a single nonblocking write before polling.
        const int ready = client->plain_ws && !retry ? 1 :
                          esp_transport_poll_write(client->transport, poll_ms);
        if (ready > 0) {
            if (timeout != 0 && _tick_get_ms() >= deadline_ms) {
                ret = session ? WS_TX_NOT_STARTED : ESP_FAIL;
                goto unlock_and_return;
            }
            const ws_frame_result_t result = ws_write_frames(client, opcode, data, len,
                                                            deadline_ms, true);
            if (result == WS_FRAME_DONE) {
                client->ping_tick_ms = _tick_get_ms();
                ret = len;
                goto unlock_and_return;
            }
            if (result == WS_FRAME_FAILED) {
                ESP_LOGE(TAG, "WS frame write failed, payload=%d", len);
                client->state = WEBSOCKET_STATE_ABORT_PENDING;
                goto unlock_and_return;
            }
            retry = true;
        }

        if (ready < 0) {
            ESP_LOGE(TAG, "WS poll_write failed: %d", ready);

            client->state = WEBSOCKET_STATE_ABORT_PENDING;
            goto unlock_and_return;
        }

        // Timeout before writing any frame bytes.
        // Safe to release the mutex and retry.
        xSemaphoreGiveRecursive(client->lock);

        if (!infinite &&
            _tick_get_ms() - start_ms >= timeout_ms) {
            ESP_LOGW(TAG, "WS TX readiness timeout");
            return session ? WS_TX_NOT_STARTED : ESP_FAIL;
        }

        // Allow RX and control frames to proceed.
        vTaskDelay(pdMS_TO_TICKS(WS_TX_YIELD_MS));
    }

unlock_and_return:
    xSemaphoreGiveRecursive(client->lock);
    return ret;
}

static int esp_websocket_client_send_with_opcode(esp_websocket_client_handle_t client, ws_transport_opcodes_t opcode, const uint8_t *data, int len, TickType_t timeout)
{
    if (!ws_pin_sender(client)) {
        return ESP_FAIL;
    }
    const int ret = ws_send_pinned(client, opcode, data, len, timeout, 0);
    portENTER_CRITICAL(&live_lock);
    --client->senders;
    portEXIT_CRITICAL(&live_lock);
    return ret;
}

int esp_websocket_client_send_queued(esp_websocket_client_handle_t client, uint32_t session,
                                     const char *data, int len, TickType_t timeout)
{
    if (!session || !ws_pin_sender(client)) {
        return ESP_FAIL;
    }
    int ret = ws_send_pinned(client, WS_TRANSPORT_OPCODES_BINARY,
                             (const uint8_t *)data, len, timeout, session);
    if (ret == WS_TX_NOT_STARTED) {
        // Only a lock/readiness timeout before the very first byte is replayable.
        ret = ws_send_pinned(client, WS_TRANSPORT_OPCODES_BINARY,
                             (const uint8_t *)data, len, pdMS_TO_TICKS(250), session);
    }
    if (ret != len) {
        // A lock timeout cannot close the transport from this task.
        // The owner checks the session before acting on the request.
        client->abort_session = session;
        ret = ESP_FAIL;
    }
    portENTER_CRITICAL(&live_lock);
    --client->senders;
    portEXIT_CRITICAL(&live_lock);
    return ret;
}

bool esp_websocket_client_is_connected(esp_websocket_client_handle_t client)
{
    if (client == NULL) {
        return false;
    }
    return client->state == WEBSOCKET_STATE_CONNECTED;
}

esp_err_t esp_websocket_register_events(esp_websocket_client_handle_t client,
                                        esp_websocket_event_id_t event,
                                        esp_event_handler_t event_handler,
                                        void *event_handler_arg)
{
    if (client == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return esp_event_handler_register_with(client->event_handle, WEBSOCKET_EVENTS, event, event_handler, event_handler_arg);
}
