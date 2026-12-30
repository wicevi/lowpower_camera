/**
 * MQTT Client Implementation
 */
#include <string.h>
#include <time.h>
#include <fcntl.h>
#include <errno.h>
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "lwip/tcpip.h"
#include "lwip/priv/tcp_priv.h"
#include "esp_tls_crypto.h"
#include "esp_crt_bundle.h"
#include "mqtt_client.h"
#include "net_module.h"
#include "storage.h"
#include "config.h"
#include "system.h"
#include "s2j.h"
#include "misc.h"
#include "mqtt.h"
#include "debug.h"
#include "utils.h"
#include "push.h"
#include "onboarding.h"

#define MQTT_CONNECT_BIT BIT(2)
#define MQTT_DISCONNECT_BIT BIT(3)
#define MQTT_PUBLISHED_BIT BIT(4)
#define MQTT_PUBLISHED_TIMEOUT_MS (20000)

#define TAG "-->MQTT"

typedef struct mdMqtt {
    EventGroupHandle_t eventGroup;
    mqttAttr_t mqtt;
    void *client;
    bool isConnected;
    SemaphoreHandle_t mutex;
    void *sendBuf;
    size_t sendBufSize;
    esp_mqtt_client_config_t cfg;
    bool useOnboardingDefault;
} mdMqtt_t;

static mdMqtt_t g_MQ = {0};
static esp_timer_handle_t s_restart_timer;

static void mqtt_restart_timer_cb(void *arg)
{
    (void)arg;
    if (sleep_is_entering_deep_sleep()) {
        ESP_LOGI(TAG, "System is entering deep sleep, skipping restart");
        return;
    }
    mqtt_restart();
}

static esp_err_t mqtt_event_handler_cb(esp_mqtt_event_handle_t event, void *handler_args)
{
    mdMqtt_t *mqtt = (mdMqtt_t *)handler_args;

    switch (event->event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT_EVENT_CONNECTED");
            if (mqtt->useOnboardingDefault) {
                char topic[ONBOARDING_TOPIC_MAX_LEN] = {0};
                if (onboarding_get_default_topic(topic, sizeof(topic)) == ESP_OK) {
                    ESP_LOGI(TAG, "Subscribing to default topic: %s", topic);
                    int msg_id = esp_mqtt_client_subscribe(mqtt->client, topic, 0);
                    if (msg_id < 0) {
                        ESP_LOGE(TAG, "Failed to subscribe to default topic");
                    } else {
                        ESP_LOGI(TAG, "Default topic subscription msg_id=%d", msg_id);
                    }
                }
            } else {
                ESP_LOGI(TAG, "Custom broker, skip onboarding topic subscribe");
                storage_upload_start();
                push_ready();
            }
            mqtt->isConnected = true;
            xEventGroupClearBits(mqtt->eventGroup, MQTT_DISCONNECT_BIT);
            xEventGroupSetBits(mqtt->eventGroup, MQTT_CONNECT_BIT);
            break;
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "MQTT_EVENT_DISCONNECTED");
            xEventGroupClearBits(mqtt->eventGroup, MQTT_CONNECT_BIT);
            xEventGroupSetBits(mqtt->eventGroup, MQTT_DISCONNECT_BIT);
            mqtt->isConnected = false;
            storage_upload_stop();
            push_exit();
            break;
        case MQTT_EVENT_SUBSCRIBED:
            ESP_LOGI(TAG, "MQTT_EVENT_SUBSCRIBED, msg_id=%d", event->msg_id);
            storage_upload_start();
            push_ready();
            break;
        case MQTT_EVENT_PUBLISHED:
            ESP_LOGI(TAG, "MQTT_EVENT_PUBLISHED, msg_id=%d", event->msg_id);
            xEventGroupSetBits(mqtt->eventGroup, MQTT_PUBLISHED_BIT);
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGI(TAG, "MQTT_EVENT_ERROR");
            push_exit();
            break;
        case MQTT_EVENT_DATA:
            ESP_LOGI(TAG, "MQTT_EVENT_DATA, topic=%.*s", event->topic_len, event->topic);
            if (onboarding_is_default_topic(event->topic, event->topic_len)) {
                ESP_LOGI(TAG, "Received config from default topic (%d bytes)", event->data_len);
                bool mqtt_changed = false;
                if (onboarding_handle_config(event->data, event->data_len, &mqtt_changed) == ESP_OK) {
                    if (mqtt_changed) {
                        ESP_LOGI(TAG, "MQTT config changed, restarting with new broker");
                        (void)esp_timer_stop(s_restart_timer);
                        esp_timer_start_once(s_restart_timer, 1);
                    } else {
                        ESP_LOGI(TAG, "Config applied, no MQTT change needed");
                    }
                }
            }
            break;
        default:
            break;
    }
    return ESP_OK;
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    mqtt_event_handler_cb(event_data, handler_args);
}

static bool json_append_raw(char *buf, size_t cap, size_t *pos, const char *s, size_t n)
{
    if (*pos >= cap || n >= cap - *pos) {
        return false;
    }
    memcpy(buf + *pos, s, n);
    *pos += n;
    return true;
}

static bool json_append_escaped(char *buf, size_t cap, size_t *pos, const char *s)
{
    if (!s) {
        return true;
    }
    for (const unsigned char *p = (const unsigned char *)s; *p != '\0'; p++) {
        unsigned char c = *p;
        if (c == '"' || c == '\\') {
            char esc[2] = {'\\', (char)c};
            if (!json_append_raw(buf, cap, pos, esc, 2)) return false;
        } else if (c == '\b') {
            if (!json_append_raw(buf, cap, pos, "\\b", 2)) return false;
        } else if (c == '\f') {
            if (!json_append_raw(buf, cap, pos, "\\f", 2)) return false;
        } else if (c == '\n') {
            if (!json_append_raw(buf, cap, pos, "\\n", 2)) return false;
        } else if (c == '\r') {
            if (!json_append_raw(buf, cap, pos, "\\r", 2)) return false;
        } else if (c == '\t') {
            if (!json_append_raw(buf, cap, pos, "\\t", 2)) return false;
        } else if (c < 0x20) {
            char uesc[7];
            int n = snprintf(uesc, sizeof(uesc), "\\u%04x", (unsigned)c);
            if (n != 6 || !json_append_raw(buf, cap, pos, uesc, 6)) return false;
        } else {
            if (*pos >= cap || cap - *pos < 2) return false;
            buf[(*pos)++] = (char)c;
        }
    }
    return true;
}

static bool json_append_kv_str(char *buf, size_t cap, size_t *pos, const char *key, const char *val, bool comma)
{
    if (comma && !json_append_raw(buf, cap, pos, ",", 1)) return false;
    if (!json_append_raw(buf, cap, pos, "\"", 1)) return false;
    if (!json_append_raw(buf, cap, pos, key, strlen(key))) return false;
    if (!json_append_raw(buf, cap, pos, "\":\"", 3)) return false;
    if (!json_append_escaped(buf, cap, pos, val)) return false;
    return json_append_raw(buf, cap, pos, "\"", 1);
}

static bool json_append_kv_i64(char *buf, size_t cap, size_t *pos, const char *key, long long val, bool comma)
{
    char tmp[64];
    int n = snprintf(tmp, sizeof(tmp), "%s\"%s\":%lld", comma ? "," : "", key, val);
    if (n <= 0 || (size_t)n >= sizeof(tmp)) return false;
    return json_append_raw(buf, cap, pos, tmp, (size_t)n);
}

static bool json_append_kv_u64(char *buf, size_t cap, size_t *pos, const char *key, unsigned long long val, bool comma)
{
    char tmp[64];
    int n = snprintf(tmp, sizeof(tmp), "%s\"%s\":%llu", comma ? "," : "", key, val);
    if (n <= 0 || (size_t)n >= sizeof(tmp)) return false;
    return json_append_raw(buf, cap, pos, tmp, (size_t)n);
}

char *push_build_json_payload(queueNode_t *node, size_t *out_len)
{
    esp_err_t res = ESP_OK;
    size_t picSize = 0;
    deviceInfo_t device;
    const char *snapType = NULL;
    char time_str[32];
    char upload_time_str[32];
    static const char header[] = "data:image/jpeg;base64,";
    const size_t header_len = sizeof(header) - 1;

    if (!node || !node->data || node->len == 0 || !g_MQ.sendBuf || g_MQ.sendBufSize < 1024) {
        ESP_LOGE(TAG, "Invalid node or sendBuf for JSON payload");
        return NULL;
    }

    switch (node->type) {
        case SNAP_ALARMIN:
            snapType = "Alarm in";
            break;
        case SNAP_PIR:
            snapType = "PIR";
            break;
        case SNAP_BUTTON:
            snapType = "Button";
            break;
        case SNAP_TIMER:
            snapType = "Timer";
            break;
        default:
            snapType = "Unknown";
            break;
    }

    cfg_get_device_info(&device);
    struct tm tm_cap;
    struct tm tm_up;
    time_t t = node->pts / 1000;
    localtime_r(&t, &tm_cap);
    strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", &tm_cap);
    time_t upload_t = time(NULL);
    localtime_r(&upload_t, &tm_up);
    strftime(upload_time_str, sizeof(upload_time_str), "%Y-%m-%d %H:%M:%S", &tm_up);

    size_t expected_b64_len = ((node->len + 2) / 3) * 4;
    char *buf = (char *)g_MQ.sendBuf;
    const size_t cap = g_MQ.sendBufSize;
    size_t pos = 0;

    bool ok = true;
    ok = ok && json_append_raw(buf, cap, &pos, "{", 1);
    ok = ok && json_append_kv_u64(buf, cap, &pos, "ts", (unsigned long long)node->pts, false);
    ok = ok && json_append_raw(buf, cap, &pos, ",\"values\":{", 11);
    ok = ok && json_append_kv_str(buf, cap, &pos, "devName", device.name, false);
    ok = ok && json_append_kv_str(buf, cap, &pos, "devMac", device.mac, true);
    ok = ok && json_append_kv_str(buf, cap, &pos, "devSn", device.sn, true);
    ok = ok && json_append_kv_str(buf, cap, &pos, "hwVersion", device.hardVersion, true);
    ok = ok && json_append_kv_str(buf, cap, &pos, "fwVersion", device.softVersion, true);
    ok = ok && json_append_kv_i64(buf, cap, &pos, "battery", (long long)misc_get_battery_voltage_rate(), true);
    ok = ok && json_append_kv_i64(buf, cap, &pos, "batteryVoltage", (long long)misc_get_battery_voltage(), true);
    ok = ok && json_append_kv_str(buf, cap, &pos, "snapType", snapType, true);
    ok = ok && json_append_kv_str(buf, cap, &pos, "localtime", time_str, true);
    ok = ok && json_append_kv_str(buf, cap, &pos, "uploadtime", upload_time_str, true);
    ok = ok && json_append_kv_u64(buf, cap, &pos, "imageSize", (unsigned long long)(expected_b64_len + header_len), true);
    ok = ok && json_append_raw(buf, cap, &pos, ",\"image\":\"", 10);
    ok = ok && json_append_raw(buf, cap, &pos, header, header_len);
    if (!ok) {
        ESP_LOGE(TAG, "JSON header overflow (pos=%zu, cap=%zu)", pos, cap);
        return NULL;
    }

    /* Need room for base64 output + closing "\"}}" + NUL */
    if (pos + expected_b64_len + 4 > cap) {
        ESP_LOGE(TAG, "Buffer too small: required=%zu, available=%zu",
                 expected_b64_len + 4, cap - pos);
        return NULL;
    }

    res = esp_crypto_base64_encode((unsigned char *)(buf + pos), cap - pos - 3, &picSize, node->data, node->len);
    if (res < 0) {
        ESP_LOGE(TAG, "base64_encode failed");
        return NULL;
    }
    pos += picSize;

    if (!json_append_raw(buf, cap, &pos, "\"}}", 3)) {
        ESP_LOGE(TAG, "JSON footer overflow");
        return NULL;
    }
    buf[pos] = '\0';

    if (out_len) {
        *out_len = pos;
    }
    return buf;
}

typedef struct {
    uint16_t remote_port;
    bool found_pcb;
    bool has_pending;
    SemaphoreHandle_t done;
} mqtt_tcp_drain_ctx_t;

static void mqtt_tcp_check_pending_cb(void *arg)
{
    mqtt_tcp_drain_ctx_t *ctx = (mqtt_tcp_drain_ctx_t *)arg;
    ctx->found_pcb = false;
    ctx->has_pending = false;
    for (struct tcp_pcb *pcb = tcp_active_pcbs; pcb != NULL; pcb = pcb->next) {
        if (pcb->remote_port == ctx->remote_port && pcb->state == ESTABLISHED) {
            ctx->found_pcb = true;
            if (pcb->unsent != NULL || pcb->unacked != NULL) {
                ctx->has_pending = true;
                break;
            }
        }
    }
    xSemaphoreGive(ctx->done);
}

/* Wait until lwIP's unsent and unacked queues for the MQTT broker TCP connection
 * are completely empty (all bytes transmitted and TCP-ACKed by the remote broker),
 * preventing sleep_start() -> wifi_close() from truncating up to 32 KB of buffered
 * QoS 0 tail data.
 *
 * Lifetime safety: whenever tcpip_callback() returns ERR_OK, we ALWAYS wait with
 * portMAX_DELAY for the callback to signal `done` before returning or reusing `ctx`,
 * eliminating any stack use-after-free on `ctx` / `sem_buf`. */
static bool mqtt_wait_tcp_tx_drain(uint16_t remote_port, uint32_t timeout_ms)
{
    if (remote_port == 0) {
        return true;
    }
    StaticSemaphore_t sem_buf;
    SemaphoreHandle_t done = xSemaphoreCreateBinaryStatic(&sem_buf);
    mqtt_tcp_drain_ctx_t ctx = {
        .remote_port = remote_port,
        .found_pcb = false,
        .has_pending = true,
        .done = done,
    };

    int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while (esp_timer_get_time() < deadline_us) {
        if (!g_MQ.isConnected) {
            return false;
        }
        ctx.found_pcb = false;
        ctx.has_pending = true;
        if (tcpip_callback(mqtt_tcp_check_pending_cb, &ctx) == ERR_OK) {
            /* Blocking take guarantees tcpip_thread has finished touching `ctx`
             * before this stack frame can unwind. */
            xSemaphoreTake(done, portMAX_DELAY);
            if (!ctx.found_pcb) {
                ESP_LOGW(TAG, "TCP PCB on port %u not in ESTABLISHED state; drain failed",
                         (unsigned)remote_port);
                return false;
            }
            if (!ctx.has_pending) {
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGW(TAG, "TCP TX drain timed out after %lu ms on port %u",
             (unsigned long)timeout_ms, (unsigned)remote_port);
    return false;
}

esp_err_t mqtt_publish_node(queueNode_t *node)
{
    mqttAttr_t mqtt;

    if (!g_MQ.isConnected) {
        return ESP_FAIL;
    }

    cfg_get_mqtt_attr(&mqtt);
    if (!mqtt.enable) {
        ESP_LOGI(TAG, "MQTT is disabled (mqtt:enable=0); refusing publish");
        return ESP_FAIL;
    }
    if (mqtt.topic[0] == '\0') {
        if (g_MQ.useOnboardingDefault) {
            ESP_LOGE(TAG, "MQTT topic is empty");
            return ESP_FAIL;
        }
        snprintf(mqtt.topic, sizeof(mqtt.topic), "%s", MQTT_DEFAULT_TOPIC);
        ESP_LOGW(TAG, "MQTT topic empty; using default topic: %s", mqtt.topic);
    }

    size_t json_len = 0;
    char *json_str = push_build_json_payload(node, &json_len);
    if (json_str == NULL) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Publishing to topic: %s, qos: %d, len: %zu", mqtt.topic, mqtt.qos, json_len);
    int res = esp_mqtt_client_publish(g_MQ.client, mqtt.topic, json_str, (int)json_len, mqtt.qos, 0);

    if (res < 0) {
        return ESP_FAIL;
    }

    if (mqtt.qos == 0) {
        /* Ensure the entire TCP send buffer (up to 32 KB) is transmitted and
         * TCP-ACKed by the broker before returning PUSH SUCCESS / entering sleep. */
        uint32_t drain_timeout_ms = (netModule_is_cat1() || netModule_is_mmwifi()) ? 10000 : 5000;
        if (!mqtt_wait_tcp_tx_drain((uint16_t)g_MQ.mqtt.port, drain_timeout_ms)) {
            ESP_LOGW(TAG, "QoS 0 TCP TX drain incomplete; treating publish as failed");
            return ESP_FAIL;
        }
        return ESP_OK;
    }

    EventBits_t uxBits = xEventGroupWaitBits(g_MQ.eventGroup, MQTT_PUBLISHED_BIT, true, true,
                                              pdMS_TO_TICKS(MQTT_PUBLISHED_TIMEOUT_MS));
    return (uxBits & MQTT_PUBLISHED_BIT) ? ESP_OK : ESP_FAIL;
}

static void mqtt_esp_config(mdMqtt_t *m)
{
    esp_mqtt_client_config_t *c = &m->cfg;

    memset(c, 0, sizeof(esp_mqtt_client_config_t));
    cfg_get_mqtt_attr(&m->mqtt);
    /* If no user-defined host, fall back to onboarding defaults */
    m->useOnboardingDefault = false;
    if (m->mqtt.host[0] == '\0') {
        snprintf(m->mqtt.host, sizeof(m->mqtt.host), "%s", onboarding_get_default_host());
        m->mqtt.port = onboarding_get_default_port();
        m->useOnboardingDefault = true;
        ESP_LOGI(TAG, "Using default onboarding broker: %s:%lu",
                 m->mqtt.host, (unsigned long)m->mqtt.port);
    }

    strip_mqtt_scheme(m->mqtt.host);
    c->broker.address.hostname = m->mqtt.host;
    c->broker.address.port = m->mqtt.port;
    c->broker.address.transport = m->mqtt.tlsEnable ? MQTT_TRANSPORT_OVER_SSL : MQTT_TRANSPORT_OVER_TCP;
    c->credentials.username = m->mqtt.user;
    c->credentials.client_id = m->mqtt.clientId;
    /* Keep esp-mqtt's 6 KB default stack for both plain-TCP and TLS sessions
     * so event dispatch, cJSON onboarding callbacks, NVS writes, and mbedtls
     * all run with comfortable stack headroom. */
    c->task.stack_size = 6 * 1024;
    /* Use 16 KB TX buffer on Wi-Fi (allocated in PSRAM) to eliminate 1 KB
     * fragmentation on 100-300 KB image payloads; keep conservative 4 KB on
     * narrowband CAT1/HaLow links to avoid head-of-line bufferbloat. */
    c->buffer.out_size = (netModule_is_cat1() || netModule_is_mmwifi()) ? (4 * 1024) : (16 * 1024);
    c->network.disable_auto_reconnect = true;
    if (strlen(m->mqtt.password)) {
        c->credentials.authentication.password = m->mqtt.password;
    }
    if (m->mqtt.tlsEnable) {
        if (strlen(m->mqtt.caName)) {
            c->broker.verification.certificate = filesystem_read(MQTT_CA_PATH);
        } else {
            c->broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
        }
        if (strlen(m->mqtt.certName) && strlen(m->mqtt.keyName)) {
            c->credentials.authentication.certificate = filesystem_read(MQTT_CERT_PATH);
            c->credentials.authentication.key = filesystem_read(MQTT_KEY_PATH);
        }
        c->network.timeout_ms = 15000;
        c->broker.verification.use_global_ca_store = false;
    }
    ESP_LOGI(TAG, "HOST:%s, USER:%s PSW:%s, PORT:%ld, TLS:%d",
             m->mqtt.host, m->mqtt.user, m->mqtt.password, m->mqtt.port, m->mqtt.tlsEnable);
}

static void mqtt_free_tls_certs(mdMqtt_t *m)
{
    esp_mqtt_client_config_t *c = &m->cfg;

    if (c->broker.verification.certificate) {
        free((void *)c->broker.verification.certificate);
        c->broker.verification.certificate = NULL;
    }
    if (c->credentials.authentication.certificate) {
        free((void *)c->credentials.authentication.certificate);
        c->credentials.authentication.certificate = NULL;
    }
    if (c->credentials.authentication.key) {
        free((void *)c->credentials.authentication.key);
        c->credentials.authentication.key = NULL;
    }
}

static int8_t mqtt_esp_start(mdMqtt_t *m)
{
    mqtt_esp_config(m);
    m->client = esp_mqtt_client_init(&m->cfg);
    if (!m->client) {
        return -1;
    }
    esp_mqtt_client_register_event(m->client, ESP_EVENT_ANY_ID, mqtt_event_handler, m);
    return esp_mqtt_client_start(m->client);
}

static int8_t mqtt_esp_stop(mdMqtt_t *m, bool drain_tx)
{
    if (!m->client) {
        return -1;
    }
    if (drain_tx && m->isConnected) {
        (void)mqtt_wait_tcp_tx_drain((uint16_t)m->mqtt.port, 2000);
    }
    esp_mqtt_client_disconnect(m->client);
    esp_mqtt_client_stop(m->client);
    esp_mqtt_client_destroy(m->client);
    mqtt_free_tls_certs(m);
    m->client = NULL;
    m->isConnected = false;
    return 0;
}

static int do_sendrate_cmd(int argc, char **argv)
{
    (void) argc;
    (void) argv;
    return ESP_OK;
}

/*
 * One-shot broker connectivity probe: brings up a dedicated client with the
 * saved (or onboarding-default) parameters, reports the verdict, tears it
 * down. Config mode skips the resident client to save RAM next to BLE, so
 * this is the way to answer "can this device reach my broker?".
 *
 * "mqtttest"        - lightweight: raw TCP connect + MQTT CONNECT/CONNACK
 *                     handshake, runs on the console task stack (works in
 *                     config mode where the esp-mqtt task would not fit).
 * "mqtttest full"   - full esp-mqtt client (validates TLS/auth paths); needs
 *                     the RAM headroom of snapshot/schedule mode.
 */
#define MQTTTEST_TIMEOUT_MS 15000
#define MQTTTEST_OK_BIT   BIT(0)
#define MQTTTEST_FAIL_BIT BIT(1)

static void mqtttest_event_handler(void *args, esp_event_base_t base, int32_t id, void *data)
{
    if (id == MQTT_EVENT_CONNECTED) {
        xEventGroupSetBits((EventGroupHandle_t)args, MQTTTEST_OK_BIT);
    } else if (id == MQTT_EVENT_DISCONNECTED || id == MQTT_EVENT_ERROR) {
        xEventGroupSetBits((EventGroupHandle_t)args, MQTTTEST_FAIL_BIT);
    }
}

/* Hand-built MQTT v3.1.1 CONNECT on a raw socket; reports the CONNACK verdict. */
static int mqtttest_tcp_probe(mdMqtt_t *m)
{
    const char *cid = (m->mqtt.clientId[0] != '\0') ? m->mqtt.clientId : "ne101-mqtttest";

    struct hostent *he = gethostbyname(m->mqtt.host);
    if (he == NULL || he->h_addr_list[0] == NULL) {
        printf("mqtttest: DNS lookup failed for %s\n", m->mqtt.host);
        return ESP_FAIL;
    }
    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons((uint16_t) m->mqtt.port);
    dst.sin_addr = *((struct in_addr *) he->h_addr_list[0]);

    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) {
        printf("mqtttest: socket failed, errno %d\n", errno);
        return ESP_FAIL;
    }
    fcntl(s, F_SETFL, O_NONBLOCK);
    if (connect(s, (struct sockaddr *) &dst, sizeof(dst)) != 0 && errno != EINPROGRESS) {
        printf("mqtttest: connect to %s:%lu failed, errno %d\n",
               m->mqtt.host, (unsigned long) m->mqtt.port, errno);
        close(s);
        return ESP_FAIL;
    }
    fd_set wset;
    FD_ZERO(&wset);
    FD_SET(s, &wset);
    struct timeval tv = { .tv_sec = 6, .tv_usec = 0 };
    if (select(s + 1, NULL, &wset, NULL, &tv) <= 0) {
        printf("mqtttest: TCP connect to %s:%lu timed out\n",
               m->mqtt.host, (unsigned long) m->mqtt.port);
        close(s);
        return ESP_FAIL;
    }
    int soerr = 0;
    socklen_t slen = sizeof(soerr);
    getsockopt(s, SOL_SOCKET, SO_ERROR, &soerr, &slen);
    if (soerr != 0) {
        printf("mqtttest: TCP connect to %s:%lu refused, errno %d\n",
               m->mqtt.host, (unsigned long) m->mqtt.port, soerr);
        close(s);
        return ESP_FAIL;
    }

    if (m->mqtt.tlsEnable) {
        close(s);
        printf("mqtttest: TCP REACHABLE %s:%lu (DNS + TCP OK; TLS enabled, skipping plaintext MQTT CONNECT to protect credentials; run 'mqtttest full' in snapshot/schedule mode for TLS/auth check)\n",
               m->mqtt.host, (unsigned long) m->mqtt.port);
        return ESP_OK;
    }

    /* handshake phase: blocking socket, 5s receive timeout */
    fcntl(s, F_SETFL, 0);
    tv.tv_sec = 5;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    const bool has_auth = (m->mqtt.user[0] != '\0');
    const char *fields[3] = { cid, m->mqtt.user, m->mqtt.password };
    const int nfields = has_auth ? 3 : 1;

    /* Variable header (10 bytes) + length-prefixed payload fields. */
    size_t rem_len = 10;
    for (int i = 0; i < nfields; i++) {
        rem_len += 2 + strlen(fields[i]);
    }

    /* MQTT v3.1.1 §2.2.3 base-128 Remaining Length encoding (1..4 bytes). */
    uint8_t rem_enc[4];
    size_t rem_enc_len = 0;
    size_t x = rem_len;
    do {
        uint8_t enc = (uint8_t)(x % 128);
        x /= 128;
        if (x > 0) {
            enc |= 0x80;
        }
        rem_enc[rem_enc_len++] = enc;
    } while (x > 0 && rem_enc_len < sizeof(rem_enc));

    uint8_t pkt[512];
    if (x > 0 || 1 + rem_enc_len + rem_len > sizeof(pkt)) {
        printf("mqtttest: CONNECT packet too large (%zu bytes)\n",
               1 + rem_enc_len + rem_len);
        close(s);
        return ESP_FAIL;
    }

    size_t n = 0;
    pkt[n++] = 0x10; /* CONNECT */
    memcpy(&pkt[n], rem_enc, rem_enc_len);
    n += rem_enc_len;
    pkt[n++] = 0x00; pkt[n++] = 0x04;
    memcpy(&pkt[n], "MQTT", 4);
    n += 4;
    pkt[n++] = 0x04;  /* protocol level 4 (v3.1.1) */
    pkt[n++] = has_auth ? 0xC2 : 0x02; /* clean session [+ username + password] */
    pkt[n++] = 0x00; pkt[n++] = 0x3C; /* keep-alive 60s */
    /* payload: client id, then optional username and password */
    for (int i = 0; i < nfields; i++) {
        size_t l = strlen(fields[i]);
        pkt[n++] = (uint8_t) (l >> 8);
        pkt[n++] = (uint8_t) l;
        memcpy(&pkt[n], fields[i], l);
        n += l;
    }

    if (send(s, pkt, n, 0) != (int) n) {
        printf("mqtttest: send failed, errno %d\n", errno);
        close(s);
        return ESP_FAIL;
    }
    uint8_t ack[4] = {0};
    size_t got = 0;
    while (got < sizeof(ack)) {
        int r = recv(s, &ack[got], sizeof(ack) - got, 0);
        if (r <= 0) {
            break;
        }
        got += (size_t) r;
    }
    close(s);

    if (got < sizeof(ack) || ack[0] != 0x20) {
        printf("mqtttest: %s:%lu answered TCP but no CONNACK (not an MQTT listener?)\n",
               m->mqtt.host, (unsigned long) m->mqtt.port);
        return ESP_FAIL;
    }
    if (ack[3] == 0) {
        printf("mqtttest: CONNECTED to %s:%lu (broker accepted)\n",
               m->mqtt.host, (unsigned long) m->mqtt.port);
        return ESP_OK;
    }
    printf("mqtttest: broker REFUSED, CONNACK code %u"
           " (1=protocol, 2=clientid, 3=unavailable, 4=bad user/pass, 5=not authorized)\n",
           (unsigned) ack[3]);
    return ESP_FAIL;
}

static int do_mqtttest_cmd(int argc, char **argv)
{
    bool full = (argc > 1 && strcmp(argv[1], "full") == 0);

    if (g_MQ.client) {
        printf("mqtttest: resident client is up, connected=%s\n", g_MQ.isConnected ? "yes" : "no");
        return ESP_OK;
    }

    mdMqtt_t m; /* local, no shared state touched */
    memset(&m, 0, sizeof(m));
    mqtt_esp_config(&m);

    if (!full) {
        mqtttest_tcp_probe(&m);
        mqtt_free_tls_certs(&m);
        return ESP_OK;
    }

    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&m.cfg);
    if (client == NULL) {
        printf("mqtttest: client init failed (out of memory; try in snapshot/schedule mode)\n");
        mqtt_free_tls_certs(&m);
        return ESP_OK;
    }

    EventGroupHandle_t eg = xEventGroupCreate();
    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtttest_event_handler, eg);
    esp_mqtt_client_start(client);

    printf("mqtttest: connecting to %s:%lu ...\n", m.mqtt.host, (unsigned long) m.mqtt.port);
    EventBits_t bits = xEventGroupWaitBits(eg, MQTTTEST_OK_BIT | MQTTTEST_FAIL_BIT,
                                           pdTRUE, pdFALSE, pdMS_TO_TICKS(MQTTTEST_TIMEOUT_MS));
    if (bits & MQTTTEST_OK_BIT) {
        printf("mqtttest: CONNECTED to %s:%lu\n", m.mqtt.host, (unsigned long) m.mqtt.port);
    } else if (bits & MQTTTEST_FAIL_BIT) {
        printf("mqtttest: FAILED to connect to %s:%lu (refused or TLS error, see logs)\n",
               m.mqtt.host, (unsigned long) m.mqtt.port);
    } else {
        printf("mqtttest: TIMEOUT after %d ms (host unreachable?)\n", MQTTTEST_TIMEOUT_MS);
    }

    esp_mqtt_client_disconnect(client);
    esp_mqtt_client_stop(client);
    esp_mqtt_client_destroy(client);
    mqtt_free_tls_certs(&m);
    vEventGroupDelete(eg);
    return ESP_OK;
}

static esp_console_cmd_t g_cmd[] = {
    ESP_CONSOLE_CMD_INIT("sendrate", "mqtt send success rate", NULL, do_sendrate_cmd, NULL),
    ESP_CONSOLE_CMD_INIT("mqtttest", "one-shot broker connect test", NULL, do_mqtttest_cmd, NULL),
};

void mqtt_open(void)
{
    memset(&g_MQ, 0, sizeof(mdMqtt_t));
    const esp_timer_create_args_t restart_timer_args = {
        .callback = mqtt_restart_timer_cb,
        .name = "mqtt_restart",
    };
    ESP_ERROR_CHECK(esp_timer_create(&restart_timer_args, &s_restart_timer));
    g_MQ.eventGroup = xEventGroupCreate();
    g_MQ.mutex = xSemaphoreCreateMutex();
    g_MQ.sendBuf = malloc(PUSH_SEND_BUFFER_SIZE);
    assert(g_MQ.sendBuf);
    g_MQ.sendBufSize = PUSH_SEND_BUFFER_SIZE;
    debug_cmd_add(g_cmd, sizeof(g_cmd) / sizeof(esp_console_cmd_t));
}

void mqtt_start(void)
{
    uint8_t enable = 1;
    cfg_get_u8(KEY_MQTT_ENABLE, &enable, 1);
    if (!enable) {
        ESP_LOGI(TAG, "MQTT disabled (mqtt:enable=0); not starting client");
        return;
    }

    xSemaphoreTake(g_MQ.mutex, portMAX_DELAY);
    if (g_MQ.client) {
        xSemaphoreGive(g_MQ.mutex);
        return;
    }
    ESP_LOGI(TAG, "mqtt esp start");
    mqtt_esp_start(&g_MQ);
    xSemaphoreGive(g_MQ.mutex);
}

void mqtt_stop_ex(bool drain_tx)
{
    if (s_restart_timer) {
        esp_timer_stop(s_restart_timer);
    }
    xSemaphoreTake(g_MQ.mutex, portMAX_DELAY);
    if (!g_MQ.client) {
        xSemaphoreGive(g_MQ.mutex);
        return;
    }
    mqtt_esp_stop(&g_MQ, drain_tx);
    xSemaphoreGive(g_MQ.mutex);
    ESP_LOGI(TAG, "esp_mqtt_client_stop");
}

void mqtt_stop(void)
{
    mqtt_stop_ex(false);
}

void mqtt_restart(void)
{
    xSemaphoreTake(g_MQ.mutex, portMAX_DELAY);
    if (g_MQ.client) {
        mqtt_esp_stop(&g_MQ, false);
    }
    uint8_t enable = 1;
    cfg_get_u8(KEY_MQTT_ENABLE, &enable, 1);
    if (!enable) {
        ESP_LOGI(TAG, "MQTT disabled (mqtt:enable=0); not restarting client");
        xSemaphoreGive(g_MQ.mutex);
        return;
    }
    ESP_LOGI(TAG, "mqtt esp restart");
    mqtt_esp_start(&g_MQ);
    xSemaphoreGive(g_MQ.mutex);
}

void mqtt_close(void)
{
    if (s_restart_timer) {
        esp_timer_stop(s_restart_timer);
        esp_timer_delete(s_restart_timer);
        s_restart_timer = NULL;
    }
    xSemaphoreTake(g_MQ.mutex, portMAX_DELAY);
    if (g_MQ.client) {
        mqtt_esp_stop(&g_MQ, false);
    }
    xSemaphoreGive(g_MQ.mutex);
    if (g_MQ.sendBuf) {
        free(g_MQ.sendBuf);
        g_MQ.sendBuf = NULL;
    }
}

bool mqtt_is_connected(void)
{
    return g_MQ.isConnected;
}
