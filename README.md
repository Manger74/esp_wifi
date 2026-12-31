# ESP Wifi

This project turns a ESP32 into a very simple USB Wifi adapter. The main
purpose of this is to be used with the FPGA Companion and to provide wireless
network connectivity to it.

This ESP-IDF firmware turns an ESP32 into a transparent **serial-to-WiFi
network adapter**. It is closer to a USB WiFi dongle than to a PPP modem:

- The host runs its own complete TCP/IP stack (lwIP, Linux, ...). The host
  owns its IP address, does its own DHCP, ARP, DNS, IPv6 etc.
- Raw Ethernet II frames go over the UART or USB. The ESP32 passes them 1:1 to and
  from its WiFi station interface. There is no IP stack, NAT or DHCP on the
  ESP32.
- A small command channel on the same link handles scanning, connecting,
  disconnecting and status. This is the job a WiFi driver plus
  wpa_supplicant would do on a PC.

Compared to the previous esp_ppp variant, the host is a real member of the WiFi
LAN with its own IP address. It can receive broadcasts and multicasts
(mDNS, SSDP, ...) and accept incoming connections. It needs an
Ethernet-capable IP stack instead of a PPP client.

## Build

Requires ESP-IDF >= 5.2. The firmware was tested to build with v5.4.1.

| Dongle | Chip | Link | Build |
|--------|------|------|-------|
| ESP32-KEY and other ESP32 boards | ESP32 | USB-serial chip, 921600 baud | `idf.py build`, see below |
| ESP32-C3 Super Mini | ESP32-C3 | native USB | `build-c3` |
| LILYGO T-Dongle-S3 | ESP32-S3 | native USB | `build-s3` |
| ESP32-S3 Super Mini | ESP32-S3 | native USB | `build-s3-supermini` |

```
. $HOME/esp-idf/export.sh
idf.py set-target esp32
idf.py menuconfig        # optional, "esp_wifi Bridge Configuration"
idf.py build
idf.py -p /dev/ttyUSB0 flash
```

### ESP32-C3 and ESP32-S3 with native USB

Boards which connect the USB port directly to the chip, e.g. the ESP32-C3
Super Mini or the LILYGO T-Dongle-S3, use the chip's USB serial/JTAG
controller instead of a UART. They show up as a CDC-ACM device (303a:1001)
and there is no baudrate limiting the throughput. This is the default for
these targets. Build them in their own directory, so the `sdkconfig` of the
ESP32 stays as it is:

```
idf.py -B build-c3 -D SDKCONFIG=build-c3/sdkconfig -D IDF_TARGET=esp32c3 build
idf.py -B build-s3 -D SDKCONFIG=build-s3/sdkconfig -D IDF_TARGET=esp32s3 build
```

The ESP32-S3 Super Mini has a WS2812 status LED on GPIO48. It blinks blue
while connecting and is green once connected:

```
idf.py -B build-s3-supermini -D SDKCONFIG=build-s3-supermini/sdkconfig -D IDF_TARGET=esp32s3 -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.s3_supermini" build
```

The FPGA Companion supports this device as it is, no changes are needed
there. On RP2040 and RP2350 its USB host moves one 64 byte packet per
millisecond, so the throughput is limited to 64 KB/s in each direction.

To flash, hold BOOT while plugging the board in, then e.g.
`idf.py -B build-c3 -p /dev/ttyACM0 flash`.

## Configuration (menuconfig)

| Option                       | Default  |                                    |
|------------------------------|----------|------------------------------------|
| UART port                    | 0        | UART0 = USB-serial/console port    |
| TX / RX pin                  | 1 / 3    |                                    |
| Baudrate                     | 921600   | this limits the throughput         |
| RTS/CTS flow control         | off      | recommended at high baudrates      |
| Status LED GPIO              | 10       | -1 disables, active low by default. ESP32-C3: 8, ESP32-S3: -1 |
| Status LED is a WS2812       | off      | RGB LED, e.g. of the ESP32-S3 Super Mini |
| Link to the host             | UART     | USB on ESP32-C3 and ESP32-S3       |
| Maximum WiFi transmit power  | 80       | 0.25 dBm units. ESP32-C3: 34, as many Super Mini boards don't connect at full power |
| Try other transmit powers    | off      | on ESP32-C3 and ESP32-S3: after every two failed attempts switch between the power above, 13 and 17 dBm (8.5 and 13 dBm if it is above 17 dBm). Stops once the host uses `SET_TX_POWER` |

The default UART0 is also the boot ROM/console UART. Logging is disabled in
`sdkconfig.defaults`. The boot ROM banner still appears at reset, but the
host simply discards it because it doesn't form valid CRC frames.

Throughput: 921600 baud carries about 90 KB/s per direction. The UART and
the WiFi chip both run much faster, so raise the baudrate as far as the host
side handles it. The ESP32 UART supports up to 5 Mbaud. If the UART can't
keep up with WiFi RX, frames are dropped, like on any congested NIC, and
TCP adapts.

The host must also be able to take the data at line rate: there is no flow
control, and frames are lost once the host side's buffers overflow. A host
that drains the link more slowly, such as a USB-serial adapter polled once
per USB frame, can lower the rate at runtime with `SET_BAUD`.

## Status LED

| LED      | meaning                                |
|----------|----------------------------------------|
| off      | idle, no network configured            |
| blinking | connecting / reconnecting              |
| on       | associated, frames are being forwarded |

## Important: MAC address

An 802.11 station can only send frames under its own MAC address, and the
AP only delivers frames addressed to it. The host interface **must
therefore use the ESP32's station MAC address**. Read it with `GET_INFO` or
take it from the `BOOT` event, then configure the host's netif with it. As
an alternative, the host can push its own MAC to the ESP32 with `SET_MAC`
while disconnected. That MAC is not stored and must be set again after
every ESP32 reset.

## Wire protocol

Defined in [`main/proto.h`](main/proto.h). All multi-byte values are little
endian, except the CRC.

### Framing

Each message is one SLIP (RFC 1055) frame:

```
0xC0 | type(1) | payload | crc16(2, big endian) | 0xC0
```

- SLIP escaping: `0xC0` -> `0xDB 0xDC`, `0xDB` -> `0xDB 0xDD`.
- crc16 is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection,
  `"123456789"` -> `0x29B1`). It covers type + payload.
- Frames with a bad CRC, a bad escape sequence or more than 1517 bytes are
  dropped silently. Empty frames (`0xC0 0xC0`) are ignored. Each side
  should therefore send a leading `0xC0` to flush line noise.

| type | name | direction   | payload                                    |
|------|------|-------------|--------------------------------------------|
| 0x00 | ETH  | both        | Ethernet II frame, no FCS, 14..1514 bytes  |
| 0x01 | CMD  | host -> ESP | cmd(1) tag(1) args                         |
| 0x02 | RSP  | ESP -> host | cmd(1) tag(1) status(1) data               |
| 0x03 | EVT  | ESP -> host | evt(1) data                                |

`tag` is any value the host chooses. The response echoes it back. Status:
0 = ok, 1 = invalid argument, 2 = busy, 3 = failed, 4 = unknown command.

ETH frames from the host are dropped while WiFi isn't connected. In the
other direction, ETH frames are dropped when the ESP32's queue toward the
UART is full. Responses and events are never dropped in favour of data.

### Commands

| cmd  | name       | args                                         | response data |
|------|------------|----------------------------------------------|---------------|
| 0x01 | GET_INFO   | -                                            | proto_ver(1) mac(6) max_eth(2) fw_version(str) |
| 0x02 | GET_STATUS | -                                            | state(1) bssid(6) channel(1) rssi(i8) authmode(1) ssid_len(1) ssid last_reason(1) |
| 0x03 | SCAN       | -                                            | count(1), count x { bssid(6) channel(1) rssi(i8) authmode(1) ssid_len(1) ssid } |
| 0x04 | CONNECT    | flags(1) ssid_len(1) ssid pass_len(1) pass   | - |
| 0x05 | DISCONNECT | flags(1)                                     | - |
| 0x06 | SET_MAC    | mac(6)                                       | - |
| 0x07 | GET_STATS  | -                                            | 8 x u32: eth_to_wifi, wifi_to_eth, drop_to_wifi, drop_to_host, rx_crc_err, rx_slip_err, rx_uart_ovf, reserved |
| 0x08 | SET_BAUD   | baud(4), 9600..5000000                       | - |
| 0x09 | SET_TX_POWER | power(1), 8..84 (0.25 dBm units)           | - |

- **state**: 0 = idle, 1 = connecting, 2 = connected. bssid..ssid are only
  meaningful when connected. last_reason is the ESP-IDF `wifi_err_reason_t`
  of the most recent disconnect or failed attempt (0 = none), e.g. 15/204
  usually means a wrong password and 201 means the AP wasn't found.
- **authmode**: ESP-IDF `wifi_auth_mode_t` (0 open, 1 WEP, 2 WPA, 3 WPA2,
  4 WPA/WPA2, 5 WPA2-Enterprise, 6 WPA3, 7 WPA2/WPA3, ...).
- **SCAN** answers only after the scan has finished, which takes about 2-4
  seconds. It returns at most 32 APs. While the ESP32 is still trying to
  connect, SCAN can return `busy`.
- **CONNECT** flags bit 0 stores the credentials in flash, and the ESP32
  connects automatically on every boot from then on. The response only
  says the attempt has started. The ESP32 then keeps retrying with backoff
  of up to 15 seconds, also after the link drops, until DISCONNECT. Open,
  WPA/WPA2 and WPA3 personal networks are supported. Enterprise networks
  are not.
- **DISCONNECT** flags bit 0 also erases the stored credentials.
- **SET_MAC** works only while idle, and the multicast bit must be clear.
- **SET_BAUD** changes the link baudrate. The response is still sent at the
  old rate, and the new rate applies right after it. The host then switches
  too and confirms the new rate with any valid frame, e.g. `GET_INFO`. If
  none arrives within 3 seconds, the ESP32 falls back to its configured
  rate. A reset also restores that rate, so a host should check the link
  now and then. Firmware before 0.2 answers `unknown command`. On USB it is
  accepted and has no effect.
- **SET_TX_POWER** limits the WiFi transmit power until the next reset.
  Firmware before 0.3 answers `unknown command`.

### Events

| evt  | name      | data                                   |
|------|-----------|----------------------------------------|
| 0x01 | BOOT      | proto_ver(1) mac(6), sent after every reset. Since firmware 0.4 repeated every 2s until the first valid frame arrives from the host |
| 0x02 | LINK_UP   | bssid(6) channel(1) ssid_len(1) ssid   |
| 0x03 | LINK_DOWN | reason(1), ESP-IDF `wifi_err_reason_t` |

The host should treat LINK_UP / LINK_DOWN as carrier up/down, like a
network driver. On link up it would e.g. (re)start DHCP. After BOOT, the
host should assume that the link is down.

## Testing with a Linux PC

`tools/esp_wifi_host.py` (needs pyserial) implements the host side. It can
also expose the bridge as a regular Linux network interface via TAP:

```
tools/esp_wifi_host.py -p /dev/ttyUSB0 info
tools/esp_wifi_host.py -p /dev/ttyUSB0 scan
tools/esp_wifi_host.py -p /dev/ttyUSB0 connect MySSID MyPassword --save
tools/esp_wifi_host.py -p /dev/ttyUSB0 status

sudo tools/esp_wifi_host.py -p /dev/ttyUSB0 tap        # creates espwifi0
sudo dhclient -v espwifi0                              # in another shell
ping -I espwifi0 8.8.8.8
```

In TAP mode the interface gets the ESP32's MAC, and its carrier follows the
WiFi link. You can type `scan`, `status`, `connect SSID PASS [save]`,
`disconnect [forget]`, `stats` and `quit` on stdin. To keep the PC's normal
default route, either don't let the DHCP client install a default route or
test with `ping -I espwifi0`.

The tool opens the port without toggling DTR/RTS, so the ESP32 isn't reset.
Leave the ESP-IDF monitor closed while the tool runs. Your own host software
should do the same. If it opens the port and then releases DTR before RTS,
the usual auto-reset circuit briefly pulls EN low and reboots the ESP32. A
BOOT event tells you when that has happened.
