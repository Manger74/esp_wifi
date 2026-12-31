/*
 * esp_wifi - transparent serial to WiFi bridge
 *
 * Turns an ESP32 into a "WiFi network adapter" for a host connected via
 * UART or, on chips with a USB serial/JTAG controller (ESP32-C3, ESP32-S3),
 * directly via USB, comparable to a USB WiFi dongle: the host runs its own TCP/IP
 * stack (lwIP, Linux, ...) and exchanges raw Ethernet II frames with the
 * ESP32, which forwards them 1:1 to/from the WiFi station interface. The
 * ESP32 itself does no IP processing, NAT or DHCP. A small command channel
 * on the same link is used for scanning, connecting etc.
 *
 * See proto.h and README.md for the wire protocol.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_private/wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#if CONFIG_BRIDGE_TRANSPORT_USB
#include "driver/usb_serial_jtag.h"
#else
#include "driver/uart.h"
#endif
#include "driver/gpio.h"
#if CONFIG_BRIDGE_LED_WS2812
#include "driver/rmt_tx.h"
#endif
#include "nvs_flash.h"
#include "nvs.h"
#include "proto.h"

static const char *TAG = "esp_wifi";

#define FW_VERSION          "0.4"

#if CONFIG_BRIDGE_TRANSPORT_USB
/* The driver writes a frame into its ring buffer completely or not at all.
 * There is no flow control towards the host's bulk OUT data: what doesn't fit
 * into the RX buffer is lost and shows up as a CRC error. */
#define USB_RX_BUF_SIZE     16384
#define USB_TX_BUF_SIZE     16384
/* give up on a frame if the host doesn't read, e.g. while it reboots */
#define USB_TX_TIMEOUT_MS   500
#else
#define UART_PORT           CONFIG_BRIDGE_UART_PORT_NUM
#define UART_RX_BUF_SIZE    8192
#define UART_TX_BUF_SIZE    8192
#endif

/* how long a frame from the host waits for a free WiFi TX buffer */
#define WIFI_TX_WAIT_MS     20

/* Messages waiting to be sent to the host. The last TXQ_RESERVE slots are
 * kept free for control messages, so Ethernet traffic arriving faster than
 * the link can carry it is dropped instead of blocking responses/events. */
#define TXQ_LEN             32
#define TXQ_RESERVE         4

#define NVS_NAMESPACE       "bridge"
#define NVS_KEY_SSID        "ssid"
#define NVS_KEY_PASS        "pass"

#define SCAN_MAX_APS        32
#define RECONNECT_MIN_MS    1000
#define RECONNECT_MAX_MS    15000
/* failed connection attempts before trying another transmit power */
#define TX_POWER_ATTEMPTS   2

/* the BOOT event is repeated until the host says something */
#define BOOT_REPEAT_US      (2000 * 1000LL)

#define LED_BLINK_PERIOD_US (250 * 1000)

/* frame being sent to the host: buf[0] is the frame type. len 0 marks a
 * baudrate change (u32 in buf) after everything queued before it is out */
typedef struct {
    uint16_t len;
    uint8_t buf[];
} txmsg_t;

static struct {
    uint32_t eth_to_wifi;
    uint32_t wifi_to_eth;
    uint32_t drop_to_wifi;
    uint32_t drop_to_host;
    uint32_t rx_crc_err;
    uint32_t rx_slip_err;
    uint32_t rx_uart_ovf;
    uint32_t reserved;
} s_stats;

static QueueHandle_t s_txq;
#if !CONFIG_BRIDGE_TRANSPORT_USB
static QueueHandle_t s_uart_evq;
static int64_t       s_baud_deadline;   /* fall back to default baud, 0 = no */
#endif

static volatile int  s_state = STATE_IDLE;
static volatile bool s_want_connected = false;  /* keep (re)connecting */
static volatile bool s_scan_pending = false;
static uint8_t       s_scan_tag;
static volatile uint8_t s_last_reason = 0;  /* last disconnect reason */
static int           s_reconnect_ms = RECONNECT_MIN_MS;
static esp_timer_handle_t s_reconnect_timer;
static bool          s_host_seen;       /* a valid frame has been received */
static int64_t       s_boot_next;       /* time of the next BOOT event */
#if CONFIG_BRIDGE_WIFI_TX_POWER_AUTO
static volatile bool s_power_auto = true;   /* until the host sets a power */
static int           s_power_attempts;      /* failed ones at this power */
static int           s_power_idx;
#endif
#if CONFIG_BRIDGE_LED_GPIO >= 0
static esp_timer_handle_t s_led_timer;
#endif

/* ------------------------------------------------------------------------ */
/* status LED: off = idle, blinking = connecting, on = connected             */
/* a WS2812 blinks blue and lights up green                                  */

#if CONFIG_BRIDGE_LED_WS2812

#define WS2812_HZ           10000000    /* 0.1us per tick */
#define WS2812_LEVEL        16          /* of 255, it's bright enough */

enum { LED_OFF, LED_GREEN, LED_BLUE, LED_COLORS };

static rmt_channel_handle_t s_led_chan;
static rmt_encoder_handle_t s_led_enc;
/* 24 bits in the order green, red, blue and the reset pulse */
static rmt_symbol_word_t s_led_sym[LED_COLORS][25];

static void led_write(bool on)
{
    const rmt_transmit_config_t cfg = { .flags.queue_nonblocking = true };
    int color = !on ? LED_OFF : s_state == STATE_CONNECTED ? LED_GREEN : LED_BLUE;
    rmt_transmit(s_led_chan, s_led_enc, s_led_sym[color], sizeof(s_led_sym[color]), &cfg);
}

static void led_hw_init(void)
{
    static const uint32_t grb[LED_COLORS] = { 0, WS2812_LEVEL << 16, WS2812_LEVEL };
    for (int c = 0; c < LED_COLORS; c++) {
        for (int i = 0; i < 24; i++) {
            bool one = grb[c] & (1u << (23 - i));
            s_led_sym[c][i] = (rmt_symbol_word_t) {
                .level0 = 1, .duration0 = one ? 8 : 3,
                .level1 = 0, .duration1 = one ? 4 : 9,
            };
        }
        s_led_sym[c][24] = (rmt_symbol_word_t) {
            .level0 = 0, .duration0 = 1500, .level1 = 0, .duration1 = 1500,
        };
    }

    const rmt_tx_channel_config_t chan = {
        .gpio_num = CONFIG_BRIDGE_LED_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = WS2812_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 4,
    };
    const rmt_copy_encoder_config_t enc = {};
    ESP_ERROR_CHECK(rmt_new_tx_channel(&chan, &s_led_chan));
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&enc, &s_led_enc));
    ESP_ERROR_CHECK(rmt_enable(s_led_chan));
}

#elif CONFIG_BRIDGE_LED_GPIO >= 0

static void led_write(bool on)
{
#if CONFIG_BRIDGE_LED_ACTIVE_LOW
    gpio_set_level(CONFIG_BRIDGE_LED_GPIO, on ? 0 : 1);
#else
    gpio_set_level(CONFIG_BRIDGE_LED_GPIO, on ? 1 : 0);
#endif
}

static void led_hw_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << CONFIG_BRIDGE_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
}

#endif

#if CONFIG_BRIDGE_LED_GPIO >= 0
static void led_timer_cb(void *arg)
{
    static bool on = false;
    on = !on;
    led_write(on);
}
#endif

static void led_update(void)
{
#if CONFIG_BRIDGE_LED_GPIO >= 0
    if (esp_timer_is_active(s_led_timer)) {
        esp_timer_stop(s_led_timer);
    }
    if (s_state == STATE_CONNECTED) {
        led_write(true);
    } else if (s_state == STATE_CONNECTING) {
        esp_timer_start_periodic(s_led_timer, LED_BLINK_PERIOD_US);
    } else {
        led_write(false);
    }
#endif
}

static void led_init(void)
{
#if CONFIG_BRIDGE_LED_GPIO >= 0
    led_hw_init();
    led_write(false);

    const esp_timer_create_args_t args = {
        .callback = &led_timer_cb,
        .name = "led",
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_led_timer));
#endif
}

static void set_state(int state)
{
    s_state = state;
    led_update();
}

/* ------------------------------------------------------------------------ */
/* host link: framing                                                        */

static uint16_t s_crc_table[256];

static void crc16_init(void)
{
    for (int i = 0; i < 256; i++) {
        uint16_t crc = i << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
        }
        s_crc_table[i] = crc;
    }
}

static uint16_t crc16(uint16_t crc, const uint8_t *p, size_t len)
{
    while (len--) {
        crc = (crc << 8) ^ s_crc_table[(crc >> 8) ^ *p++];
    }
    return crc;
}

static size_t slip_put(uint8_t *dst, size_t n, const uint8_t *src, size_t len)
{
    while (len--) {
        uint8_t c = *src++;
        if (c == SLIP_END) {
            dst[n++] = SLIP_ESC;
            dst[n++] = SLIP_ESC_END;
        } else if (c == SLIP_ESC) {
            dst[n++] = SLIP_ESC;
            dst[n++] = SLIP_ESC_ESC;
        } else {
            dst[n++] = c;
        }
    }
    return n;
}

/* Queues a message for the host. Ethernet data (is_data) is dropped if the
 * queue is (nearly) full, control messages wait for a free slot. */
static bool host_send(uint8_t type, const void *hdr, size_t hlen,
                      const void *data, size_t dlen, bool is_data)
{
    if (1 + hlen + dlen > 1 + PROTO_PAYLOAD_MAX) {
        return false;
    }
    if (is_data && uxQueueSpacesAvailable(s_txq) <= TXQ_RESERVE) {
        s_stats.drop_to_host++;
        return false;
    }

    txmsg_t *m = malloc(sizeof(txmsg_t) + 1 + hlen + dlen);
    if (!m) {
        if (is_data) {
            s_stats.drop_to_host++;
        }
        return false;
    }
    m->len = 1 + hlen + dlen;
    m->buf[0] = type;
    if (hlen) {
        memcpy(m->buf + 1, hdr, hlen);
    }
    if (dlen) {
        memcpy(m->buf + 1 + hlen, data, dlen);
    }

    if (xQueueSend(s_txq, &m, is_data ? 0 : pdMS_TO_TICKS(500)) != pdTRUE) {
        free(m);
        if (is_data) {
            s_stats.drop_to_host++;
        }
        return false;
    }
    return true;
}

static void send_rsp(uint8_t cmd, uint8_t tag, uint8_t status, const void *data, size_t len)
{
    uint8_t hdr[3] = { cmd, tag, status };
    host_send(FT_RSP, hdr, sizeof(hdr), data, len, false);
}

static void send_evt(uint8_t evt, const void *data, size_t len)
{
    host_send(FT_EVT, &evt, 1, data, len, false);
}

static void link_tx_task(void *arg)
{
    /* worst case every byte escaped, plus CRC and two END markers */
    static uint8_t enc[2 * (1 + PROTO_PAYLOAD_MAX + 2) + 2];

    for (;;) {
        txmsg_t *m;
        xQueueReceive(s_txq, &m, portMAX_DELAY);

#if !CONFIG_BRIDGE_TRANSPORT_USB
        if (m->len == 0) {
            uint32_t baud;
            memcpy(&baud, m->buf, sizeof(baud));
            free(m);
            uart_wait_tx_done(UART_PORT, pdMS_TO_TICKS(100));
            uart_set_baudrate(UART_PORT, baud);
            continue;
        }
#endif

        uint16_t crc = crc16(0xffff, m->buf, m->len);
        uint8_t crc_be[2] = { crc >> 8, crc & 0xff };

        size_t n = 0;
        enc[n++] = SLIP_END;   /* flushes any line noise on the receiver side */
        n = slip_put(enc, n, m->buf, m->len);
        n = slip_put(enc, n, crc_be, 2);
        enc[n++] = SLIP_END;
        free(m);

#if CONFIG_BRIDGE_TRANSPORT_USB
        if (usb_serial_jtag_write_bytes(enc, n, pdMS_TO_TICKS(USB_TX_TIMEOUT_MS)) <= 0) {
            s_stats.drop_to_host++;
        }
#else
        uart_write_bytes(UART_PORT, enc, n);
#endif
    }
}

/* ------------------------------------------------------------------------ */
/* WiFi <-> host data path                                                   */

/* called by the WiFi driver for every frame received on the STA interface */
static esp_err_t wifi_rx_cb(void *buffer, uint16_t len, void *eb)
{
    if (len >= PROTO_ETH_MIN && len <= PROTO_ETH_MAX) {
        if (host_send(FT_ETH, NULL, 0, buffer, len, true)) {
            s_stats.wifi_to_eth++;
        }
    }
    if (eb) {
        esp_wifi_internal_free_rx_buffer(eb);
    }
    return ESP_OK;
}

static void eth_to_wifi(uint8_t *frame, size_t len)
{
    if (s_state != STATE_CONNECTED || len < PROTO_ETH_MIN || len > PROTO_ETH_MAX) {
        s_stats.drop_to_wifi++;
        return;
    }

    /* esp_wifi_internal_tx() copies the frame, so it can be passed straight
     * from the receive buffer. Retry briefly if the driver is out of buffers. */
    TickType_t start = xTaskGetTickCount();
    for (;;) {
        int err = esp_wifi_internal_tx(WIFI_IF_STA, frame, len);
        if (err == ESP_OK) {
            s_stats.eth_to_wifi++;
            return;
        }
        if (err != ESP_ERR_NO_MEM ||
            xTaskGetTickCount() - start >= pdMS_TO_TICKS(WIFI_TX_WAIT_MS)) {
            break;
        }
        vTaskDelay(1);
    }
    s_stats.drop_to_wifi++;
}

/* ------------------------------------------------------------------------ */
/* credentials storage                                                       */

static bool creds_load(wifi_config_t *cfg)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t slen = sizeof(cfg->sta.ssid);
    size_t plen = sizeof(cfg->sta.password);
    bool ok = nvs_get_blob(h, NVS_KEY_SSID, cfg->sta.ssid, &slen) == ESP_OK &&
              nvs_get_blob(h, NVS_KEY_PASS, cfg->sta.password, &plen) == ESP_OK &&
              slen > 0;
    nvs_close(h);
    return ok;
}

static void creds_save(const wifi_config_t *cfg)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, NVS_KEY_SSID, cfg->sta.ssid, sizeof(cfg->sta.ssid));
    nvs_set_blob(h, NVS_KEY_PASS, cfg->sta.password, sizeof(cfg->sta.password));
    nvs_commit(h);
    nvs_close(h);
}

static void creds_erase(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_erase_all(h);
    nvs_commit(h);
    nvs_close(h);
}

/* ------------------------------------------------------------------------ */
/* WiFi connection management                                                */

/* connection options besides SSID/password: accept any security mode
 * (open, WPA/WPA2/WPA3-PSK) and pick the strongest AP for the SSID */
static void sta_config_defaults(wifi_config_t *cfg)
{
    cfg->sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    cfg->sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    cfg->sta.threshold.authmode = WIFI_AUTH_OPEN;
    cfg->sta.pmf_cfg.capable = true;
    cfg->sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
}

static void reconnect_timer_cb(void *arg)
{
    if (s_want_connected && s_state != STATE_CONNECTED) {
        ESP_LOGI(TAG, "reconnecting");
        esp_wifi_connect();
    }
}

/* Many ESP32-C3 Super Mini boards don't connect at full power, others don't
 * reach the AP at 8.5 dBm. So try some levels unless the host has set one. */
static void tx_power_next(void)
{
#if CONFIG_BRIDGE_WIFI_TX_POWER_AUTO
#if CONFIG_BRIDGE_WIFI_TX_POWER > 68
    static const uint8_t power[] = { CONFIG_BRIDGE_WIFI_TX_POWER, 34, 52 };
#else
    static const uint8_t power[] = { CONFIG_BRIDGE_WIFI_TX_POWER, 52, 68 };
#endif

    if (!s_power_auto || ++s_power_attempts < TX_POWER_ATTEMPTS) {
        return;
    }
    s_power_attempts = 0;
    s_power_idx = (s_power_idx + 1) % (int)sizeof(power);
    esp_wifi_set_max_tx_power((int8_t)power[s_power_idx]);
#endif
}

static void schedule_reconnect(void)
{
    if (esp_timer_is_active(s_reconnect_timer)) {
        return;
    }
    esp_timer_start_once(s_reconnect_timer, (uint64_t)s_reconnect_ms * 1000);
    s_reconnect_ms *= 2;
    if (s_reconnect_ms > RECONNECT_MAX_MS) {
        s_reconnect_ms = RECONNECT_MAX_MS;
    }
}

static void scan_done(const wifi_event_sta_scan_done_t *ev)
{
    if (!s_scan_pending) {
        esp_wifi_clear_ap_list();   /* scan started internally, e.g. by connect */
        return;
    }
    s_scan_pending = false;

    uint16_t num = SCAN_MAX_APS;
    wifi_ap_record_t *recs = calloc(SCAN_MAX_APS, sizeof(wifi_ap_record_t));
    uint8_t *out = malloc(PROTO_PAYLOAD_MAX);
    if (ev->status != 0 || !recs || !out ||
        esp_wifi_scan_get_ap_records(&num, recs) != ESP_OK) {
        esp_wifi_clear_ap_list();
        send_rsp(CMD_SCAN, s_scan_tag, ST_ERR_FAIL, NULL, 0);
        free(recs);
        free(out);
        return;
    }

    /* header is 3 bytes (cmd, tag, status), the count 1 byte, max entry 42
     * bytes: 32 entries always fit into PROTO_PAYLOAD_MAX */
    size_t n = 1;
    uint8_t count = 0;
    for (int i = 0; i < num; i++) {
        size_t slen = strnlen((const char *)recs[i].ssid, sizeof(recs[i].ssid));
        if (n + 10 + slen > PROTO_PAYLOAD_MAX - 3) {
            break;
        }
        memcpy(out + n, recs[i].bssid, 6);
        out[n + 6] = recs[i].primary;
        out[n + 7] = (uint8_t)recs[i].rssi;
        out[n + 8] = (uint8_t)recs[i].authmode;
        out[n + 9] = (uint8_t)slen;
        memcpy(out + n + 10, recs[i].ssid, slen);
        n += 10 + slen;
        count++;
    }
    out[0] = count;

    send_rsp(CMD_SCAN, s_scan_tag, ST_OK, out, n);
    free(recs);
    free(out);
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch (id) {
    case WIFI_EVENT_STA_START:
        esp_wifi_internal_reg_rxcb(WIFI_IF_STA, wifi_rx_cb);
        if (s_want_connected) {
            set_state(STATE_CONNECTING);
            esp_wifi_connect();
        }
        break;

    case WIFI_EVENT_STA_CONNECTED: {
        const wifi_event_sta_connected_t *ev = data;
        ESP_LOGI(TAG, "connected to %.*s, channel %d", ev->ssid_len, ev->ssid, ev->channel);
        esp_wifi_internal_reg_rxcb(WIFI_IF_STA, wifi_rx_cb);
        s_reconnect_ms = RECONNECT_MIN_MS;
#if CONFIG_BRIDGE_WIFI_TX_POWER_AUTO
        s_power_attempts = 0;   /* this level works, keep it */
#endif
        set_state(STATE_CONNECTED);

        uint8_t buf[6 + 1 + 1 + 32];
        uint8_t slen = ev->ssid_len > 32 ? 32 : ev->ssid_len;
        memcpy(buf, ev->bssid, 6);
        buf[6] = ev->channel;
        buf[7] = slen;
        memcpy(buf + 8, ev->ssid, slen);
        send_evt(EVT_LINK_UP, buf, 8 + slen);
        break;
    }

    case WIFI_EVENT_STA_DISCONNECTED: {
        const wifi_event_sta_disconnected_t *ev = data;
        ESP_LOGI(TAG, "disconnected, reason %d", ev->reason);
        s_last_reason = ev->reason;
        if (s_state == STATE_CONNECTED) {
            uint8_t reason = ev->reason;
            send_evt(EVT_LINK_DOWN, &reason, 1);
        } else if (s_want_connected && ev->reason != WIFI_REASON_ASSOC_LEAVE) {
            tx_power_next();
        }
        if (s_want_connected) {
            set_state(STATE_CONNECTING);
            schedule_reconnect();
        } else {
            set_state(STATE_IDLE);
        }
        break;
    }

    case WIFI_EVENT_SCAN_DONE:
        scan_done(data);
        break;

    default:
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* host commands                                                             */

static void cmd_get_info(uint8_t tag)
{
    uint8_t buf[1 + 6 + 2 + sizeof(FW_VERSION) - 1];
    buf[0] = PROTO_VERSION;
    esp_wifi_get_mac(WIFI_IF_STA, buf + 1);
    buf[7] = PROTO_ETH_MAX & 0xff;
    buf[8] = PROTO_ETH_MAX >> 8;
    memcpy(buf + 9, FW_VERSION, sizeof(FW_VERSION) - 1);
    send_rsp(CMD_GET_INFO, tag, ST_OK, buf, sizeof(buf));
}

static void cmd_get_status(uint8_t tag)
{
    uint8_t buf[1 + 6 + 1 + 1 + 1 + 1 + 32 + 1] = { 0 };
    size_t n = 11;
    wifi_ap_record_t ap;

    buf[0] = s_state;
    if (s_state == STATE_CONNECTED && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        size_t slen = strnlen((const char *)ap.ssid, sizeof(ap.ssid));
        memcpy(buf + 1, ap.bssid, 6);
        buf[7] = ap.primary;
        buf[8] = (uint8_t)ap.rssi;
        buf[9] = (uint8_t)ap.authmode;
        buf[10] = (uint8_t)slen;
        memcpy(buf + 11, ap.ssid, slen);
        n += slen;
    }
    buf[n++] = s_last_reason;
    send_rsp(CMD_GET_STATUS, tag, ST_OK, buf, n);
}

static void cmd_scan(uint8_t tag)
{
    if (s_scan_pending) {
        send_rsp(CMD_SCAN, tag, ST_ERR_BUSY, NULL, 0);
        return;
    }
    s_scan_tag = tag;
    s_scan_pending = true;
    esp_err_t err = esp_wifi_scan_start(NULL, false);
    if (err != ESP_OK) {
        s_scan_pending = false;
        send_rsp(CMD_SCAN, tag, err == ESP_ERR_WIFI_STATE ? ST_ERR_BUSY : ST_ERR_FAIL, NULL, 0);
    }
    /* response is sent from the WIFI_EVENT_SCAN_DONE handler */
}

static void cmd_connect(uint8_t tag, const uint8_t *p, size_t len)
{
    /* flags(1) ssid_len(1) ssid pass_len(1) pass */
    if (len < 3) {
        goto invalid;
    }
    uint8_t flags = p[0];
    uint8_t slen = p[1];
    if (slen < 1 || slen > 32 || len < 3 + (size_t)slen) {
        goto invalid;
    }
    uint8_t plen = p[2 + slen];
    if (plen > 64 || len != 3 + (size_t)slen + plen) {
        goto invalid;
    }

    wifi_config_t cfg = { 0 };
    memcpy(cfg.sta.ssid, p + 2, slen);
    memcpy(cfg.sta.password, p + 3 + slen, plen);
    sta_config_defaults(&cfg);

    /* drop any current connection or connection attempt */
    s_want_connected = false;
    esp_timer_stop(s_reconnect_timer);
    esp_wifi_disconnect();

    if (esp_wifi_set_config(WIFI_IF_STA, &cfg) != ESP_OK) {
        send_rsp(CMD_CONNECT, tag, ST_ERR_FAIL, NULL, 0);
        return;
    }
    if (flags & CONNECT_FLAG_SAVE) {
        creds_save(&cfg);
    }

    s_want_connected = true;
    s_reconnect_ms = RECONNECT_MIN_MS;
    set_state(STATE_CONNECTING);
    if (esp_wifi_connect() != ESP_OK) {
        schedule_reconnect();
    }
    send_rsp(CMD_CONNECT, tag, ST_OK, NULL, 0);
    return;

invalid:
    send_rsp(CMD_CONNECT, tag, ST_ERR_INVALID, NULL, 0);
}

static void cmd_disconnect(uint8_t tag, const uint8_t *p, size_t len)
{
    s_want_connected = false;
    esp_timer_stop(s_reconnect_timer);
    esp_wifi_disconnect();
    if (s_state != STATE_CONNECTED) {
        set_state(STATE_IDLE);   /* else done by the disconnect event */
    }
    if (len >= 1 && (p[0] & DISCONNECT_FLAG_FORGET)) {
        creds_erase();
    }
    send_rsp(CMD_DISCONNECT, tag, ST_OK, NULL, 0);
}

static void cmd_set_mac(uint8_t tag, const uint8_t *p, size_t len)
{
    if (len != 6 || (p[0] & 0x01)) {   /* multicast bit must not be set */
        send_rsp(CMD_SET_MAC, tag, ST_ERR_INVALID, NULL, 0);
        return;
    }
    if (s_want_connected || s_state != STATE_IDLE || s_scan_pending) {
        send_rsp(CMD_SET_MAC, tag, ST_ERR_BUSY, NULL, 0);
        return;
    }
    /* the MAC can only be changed while the interface is stopped */
    esp_wifi_stop();
    esp_err_t err = esp_wifi_set_mac(WIFI_IF_STA, p);
    esp_wifi_start();
    send_rsp(CMD_SET_MAC, tag, err == ESP_OK ? ST_OK : ST_ERR_FAIL, NULL, 0);
}

static void cmd_get_stats(uint8_t tag)
{
    uint32_t v[8];
    uint8_t buf[sizeof(v)];
    memcpy(v, &s_stats, sizeof(v));
    for (int i = 0; i < 8; i++) {
        buf[4 * i + 0] = v[i];
        buf[4 * i + 1] = v[i] >> 8;
        buf[4 * i + 2] = v[i] >> 16;
        buf[4 * i + 3] = v[i] >> 24;
    }
    send_rsp(CMD_GET_STATS, tag, ST_OK, buf, sizeof(buf));
}

#if !CONFIG_BRIDGE_TRANSPORT_USB
/* switches the baudrate once all messages queued so far have been sent */
static void queue_baud(uint32_t baud)
{
    txmsg_t *m = malloc(sizeof(txmsg_t) + sizeof(baud));
    if (!m) {
        return;
    }
    m->len = 0;
    memcpy(m->buf, &baud, sizeof(baud));
    if (xQueueSend(s_txq, &m, pdMS_TO_TICKS(500)) != pdTRUE) {
        free(m);
    }
}
#endif

static void cmd_set_baud(uint8_t tag, const uint8_t *p, size_t len)
{
    uint32_t baud = len == 4 ? p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24 : 0;
    if (baud < 9600 || baud > 5000000) {
        send_rsp(CMD_SET_BAUD, tag, ST_ERR_INVALID, NULL, 0);
        return;
    }
    send_rsp(CMD_SET_BAUD, tag, ST_OK, NULL, 0);
#if !CONFIG_BRIDGE_TRANSPORT_USB   /* USB has no baudrate */
    queue_baud(baud);
    /* the host confirms the new rate with any valid frame */
    s_baud_deadline = (baud == CONFIG_BRIDGE_UART_BAUDRATE) ? 0 :
                      esp_timer_get_time() + BAUD_CONFIRM_MS * 1000LL;
#endif
}

static void cmd_set_tx_power(uint8_t tag, const uint8_t *p, size_t len)
{
    /* the driver takes 8 .. 84, in units of 0.25 dBm */
    if (len != 1 || p[0] < 8 || p[0] > 84) {
        send_rsp(CMD_SET_TX_POWER, tag, ST_ERR_INVALID, NULL, 0);
        return;
    }
#if CONFIG_BRIDGE_WIFI_TX_POWER_AUTO
    s_power_auto = false;
#endif
    esp_err_t err = esp_wifi_set_max_tx_power((int8_t)p[0]);
    send_rsp(CMD_SET_TX_POWER, tag, err == ESP_OK ? ST_OK : ST_ERR_FAIL, NULL, 0);
}

static void handle_cmd(const uint8_t *p, size_t len)
{
    if (len < 2) {
        return;
    }
    uint8_t cmd = p[0], tag = p[1];
    p += 2;
    len -= 2;

    switch (cmd) {
    case CMD_GET_INFO:   cmd_get_info(tag);            break;
    case CMD_GET_STATUS: cmd_get_status(tag);          break;
    case CMD_SCAN:       cmd_scan(tag);                break;
    case CMD_CONNECT:    cmd_connect(tag, p, len);     break;
    case CMD_DISCONNECT: cmd_disconnect(tag, p, len);  break;
    case CMD_SET_MAC:    cmd_set_mac(tag, p, len);     break;
    case CMD_GET_STATS:  cmd_get_stats(tag);           break;
    case CMD_SET_BAUD:   cmd_set_baud(tag, p, len);    break;
    case CMD_SET_TX_POWER: cmd_set_tx_power(tag, p, len); break;
    default:
        send_rsp(cmd, tag, ST_ERR_UNKNOWN, NULL, 0);
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* host link: receiver                                                       */

static uint8_t s_rx_frame[1 + PROTO_PAYLOAD_MAX + 2];
static size_t  s_rx_len;
static bool    s_rx_esc;
static bool    s_rx_bad;     /* discard everything up to the next END */

static void rx_frame_done(void)
{
    if (s_rx_len < 3) {
        return;   /* empty frame (back-to-back ENDs) or garbage */
    }
    size_t len = s_rx_len - 2;
    uint16_t crc = ((uint16_t)s_rx_frame[len] << 8) | s_rx_frame[len + 1];
    if (crc16(0xffff, s_rx_frame, len) != crc) {
        s_stats.rx_crc_err++;
        return;
    }
    s_host_seen = true;
#if !CONFIG_BRIDGE_TRANSPORT_USB
    s_baud_deadline = 0;   /* the host talks at the current rate */
#endif

    switch (s_rx_frame[0]) {
    case FT_ETH:
        eth_to_wifi(s_rx_frame + 1, len - 1);
        break;
    case FT_CMD:
        handle_cmd(s_rx_frame + 1, len - 1);
        break;
    default:
        break;
    }
}

static void slip_rx_byte(uint8_t c)
{
    if (c == SLIP_END) {
        if (!s_rx_bad) {
            rx_frame_done();
        }
        s_rx_len = 0;
        s_rx_esc = false;
        s_rx_bad = false;
        return;
    }
    if (s_rx_bad) {
        return;
    }
    if (c == SLIP_ESC) {
        s_rx_esc = true;
        return;
    }
    if (s_rx_esc) {
        s_rx_esc = false;
        if (c == SLIP_ESC_END) {
            c = SLIP_END;
        } else if (c == SLIP_ESC_ESC) {
            c = SLIP_ESC;
        } else {
            s_stats.rx_slip_err++;
            s_rx_bad = true;
            return;
        }
    }
    if (s_rx_len >= sizeof(s_rx_frame)) {
        s_stats.rx_slip_err++;
        s_rx_bad = true;
        return;
    }
    s_rx_frame[s_rx_len++] = c;
}

/* The host may miss the BOOT event, e.g. because it's still enumerating the
 * USB device, and some hosts give up after a few unanswered commands until
 * they see one. So repeat it until the first valid frame arrives. It's sent
 * by the receiving task, so it never follows a response. */
static void boot_poll(void)
{
    int64_t now = esp_timer_get_time();
    if (s_host_seen || now < s_boot_next) {
        return;
    }
    s_boot_next = now + BOOT_REPEAT_US;

    uint8_t boot[7];
    boot[0] = PROTO_VERSION;
    esp_wifi_get_mac(WIFI_IF_STA, boot + 1);
    send_evt(EVT_BOOT, boot, sizeof(boot));
}

#if CONFIG_BRIDGE_TRANSPORT_USB

static void link_rx_task(void *arg)
{
    static uint8_t buf[2048];

    for (;;) {
        boot_poll();
        int n = usb_serial_jtag_read_bytes(buf, sizeof(buf),
                                           s_host_seen ? portMAX_DELAY : pdMS_TO_TICKS(250));
        for (int i = 0; i < n; i++) {
            slip_rx_byte(buf[i]);
        }
    }
}

static void link_init(void)
{
    usb_serial_jtag_driver_config_t cfg = {
        .rx_buffer_size = USB_RX_BUF_SIZE,
        .tx_buffer_size = USB_TX_BUF_SIZE,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
}

#else /* UART */

static void link_rx_task(void *arg)
{
    static uint8_t buf[512];
    uart_event_t ev;

    for (;;) {
        boot_poll();
        if (s_baud_deadline && esp_timer_get_time() > s_baud_deadline) {
            s_baud_deadline = 0;   /* new rate never confirmed */
            queue_baud(CONFIG_BRIDGE_UART_BAUDRATE);
        }
        if (xQueueReceive(s_uart_evq, &ev, pdMS_TO_TICKS(250)) != pdTRUE) {
            continue;
        }
        switch (ev.type) {
        case UART_DATA: {
            int n;
            while ((n = uart_read_bytes(UART_PORT, buf, sizeof(buf), 0)) > 0) {
                for (int i = 0; i < n; i++) {
                    slip_rx_byte(buf[i]);
                }
            }
            break;
        }
        case UART_FIFO_OVF:
        case UART_BUFFER_FULL:
            s_stats.rx_uart_ovf++;
            uart_flush_input(UART_PORT);
            xQueueReset(s_uart_evq);
            s_rx_bad = true;   /* current frame is incomplete */
            break;
        default:
            break;
        }
    }
}

static void link_init(void)
{
    uart_config_t cfg = {
        .baud_rate = CONFIG_BRIDGE_UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
#if CONFIG_BRIDGE_UART_HW_FLOWCTRL
        .flow_ctrl = UART_HW_FLOWCTRL_CTS_RTS,
        .rx_flow_ctrl_thresh = 100,
#else
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
#endif
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_RX_BUF_SIZE, UART_TX_BUF_SIZE,
                                        32, &s_uart_evq, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
#if CONFIG_BRIDGE_UART_HW_FLOWCTRL
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, CONFIG_BRIDGE_UART_TX_PIN, CONFIG_BRIDGE_UART_RX_PIN,
                                 CONFIG_BRIDGE_UART_RTS_PIN, CONFIG_BRIDGE_UART_CTS_PIN));
#else
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, CONFIG_BRIDGE_UART_TX_PIN, CONFIG_BRIDGE_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
#endif
}

#endif /* transport */

/* ------------------------------------------------------------------------ */

void app_main(void)
{
    led_init();
    crc16_init();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_event_loop_create_default());

    const esp_timer_create_args_t rc_args = {
        .callback = &reconnect_timer_cb,
        .name = "reconnect",
    };
    ESP_ERROR_CHECK(esp_timer_create(&rc_args, &s_reconnect_timer));

    s_txq = xQueueCreate(TXQ_LEN, sizeof(txmsg_t *));
    link_init();
    xTaskCreate(link_tx_task, "link_tx", 3072, NULL, 15, NULL);

    /* WiFi station without any esp_netif/lwIP attached: all frames go
     * through wifi_rx_cb() and esp_wifi_internal_tx() */
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    wifi_config_t cfg = { 0 };
    if (creds_load(&cfg)) {
        sta_config_defaults(&cfg);
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
        s_want_connected = true;   /* connects on WIFI_EVENT_STA_START */
    }

    ESP_ERROR_CHECK(esp_wifi_start());
    /* no power save: lowest latency and reliable broadcast reception */
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(CONFIG_BRIDGE_WIFI_TX_POWER);

    /* start accepting host commands only once WiFi is up. The task also
     * announces the start to the host */
    xTaskCreate(link_rx_task, "link_rx", 4096, NULL, 14, NULL);
}
