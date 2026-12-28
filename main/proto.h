/*
 * esp_wifi serial bridge - wire protocol definitions
 *
 * Shared between the ESP32 firmware and host implementations. See
 * README.md for the full description.
 *
 * Every message on the wire is a SLIP (RFC 1055) encoded frame:
 *
 *   END | type(1) | payload(n) | crc16(2, big endian) | END
 *
 * crc16 is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type+payload.
 * Frames with a bad CRC or invalid escape sequence are silently dropped.
 */
#ifndef PROTO_H
#define PROTO_H

#define PROTO_VERSION      1

/* SLIP special characters */
#define SLIP_END           0xC0
#define SLIP_ESC           0xDB
#define SLIP_ESC_END       0xDC
#define SLIP_ESC_ESC       0xDD

/* Largest Ethernet II frame (without FCS) carried in a FT_ETH message */
#define PROTO_ETH_MIN      14
#define PROTO_ETH_MAX      1514

/* Largest payload of any message type */
#define PROTO_PAYLOAD_MAX  PROTO_ETH_MAX

/* ---- frame types (first byte of every frame) ---- */
#define FT_ETH             0x00  /* both directions: raw Ethernet II frame */
#define FT_CMD             0x01  /* host -> ESP: cmd(1) tag(1) args...     */
#define FT_RSP             0x02  /* ESP -> host: cmd(1) tag(1) status(1) data... */
#define FT_EVT             0x03  /* ESP -> host: evt(1) data...            */

/* ---- commands (FT_CMD / FT_RSP) ---- */
/* GET_INFO: no args.
 *   rsp: proto_version(1) mac(6) max_eth(2, LE) fw_version(string) */
#define CMD_GET_INFO       0x01
/* GET_STATUS: no args.
 *   rsp: state(1) bssid(6) channel(1) rssi(1, signed) authmode(1)
 *        ssid_len(1) ssid(ssid_len) last_reason(1)
 *   bssid..ssid are only valid (and non-zero) if state == STATE_CONNECTED.
 *   last_reason is the wifi_err_reason_t of the most recent disconnect or
 *   failed connection attempt (0 = none). */
#define CMD_GET_STATUS     0x02
/* SCAN: no args. The response is sent once the scan completes (~2-4s).
 *   rsp: count(1) then count * { bssid(6) channel(1) rssi(1, signed)
 *        authmode(1) ssid_len(1) ssid(ssid_len) } */
#define CMD_SCAN           0x03
/* CONNECT: flags(1) ssid_len(1) ssid pass_len(1) pass
 *   flags bit0: store credentials in flash and auto-connect on boot.
 *   The response only acknowledges that the attempt was started; link
 *   state is reported via EVT_LINK_UP / EVT_LINK_DOWN. The ESP keeps
 *   retrying (also after a later loss of connection) until DISCONNECT. */
#define CMD_CONNECT        0x04
/* DISCONNECT: flags(1)
 *   flags bit0: also erase stored credentials */
#define CMD_DISCONNECT     0x05
/* SET_MAC: mac(6). Only allowed while not connected/connecting. */
#define CMD_SET_MAC        0x06
/* GET_STATS: no args.
 *   rsp: 8 * u32 LE: eth_to_wifi, wifi_to_eth, drop_to_wifi, drop_to_host,
 *        rx_crc_err, rx_slip_err, rx_uart_ovf, reserved */
#define CMD_GET_STATS      0x07
/* SET_BAUD: baud(4, LE), 9600..5000000. Changes the baudrate of the host
 *   link. The response still goes out at the old rate, the new one applies
 *   right after it. Unless a valid frame arrives at the new rate within
 *   BAUD_CONFIRM_MS, the ESP falls back to its configured default rate. A
 *   reset also restores the default. */
#define CMD_SET_BAUD       0x08
#define BAUD_CONFIRM_MS    3000
/* SET_TX_POWER: power(1), 8..84 in units of 0.25 dBm. Limits the WiFi
 *   transmit power until the next reset. Since firmware 0.3. */
#define CMD_SET_TX_POWER   0x09

#define CONNECT_FLAG_SAVE      0x01
#define DISCONNECT_FLAG_FORGET 0x01

/* ---- response status codes ---- */
#define ST_OK              0x00
#define ST_ERR_INVALID     0x01  /* malformed arguments */
#define ST_ERR_BUSY        0x02  /* not possible in current state */
#define ST_ERR_FAIL        0x03  /* driver/internal error */
#define ST_ERR_UNKNOWN     0x04  /* unknown command */

/* ---- events (FT_EVT) ---- */
/* BOOT: proto_version(1) mac(6). Sent after (re)start, since firmware 0.4
 *   every 2s until the first valid frame arrives from the host. */
#define EVT_BOOT           0x01
/* LINK_UP: bssid(6) channel(1) ssid_len(1) ssid */
#define EVT_LINK_UP        0x02
/* LINK_DOWN: reason(1) (802.11 / esp_wifi wifi_err_reason_t) */
#define EVT_LINK_DOWN      0x03

/* ---- link states (GET_STATUS) ---- */
#define STATE_IDLE         0
#define STATE_CONNECTING   1
#define STATE_CONNECTED    2

#endif
