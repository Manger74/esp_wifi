#!/bin/bash
# End-to-end test of the esp_wifi bridge through a Linux TAP interface.
#
#   sudo tools/tap_test.sh [/dev/ttyACM0]
#
# The ESP32 must already be connected to WiFi (esp_wifi_host.py connect ...).
# The TAP interface is moved into a private network namespace so the test
# neither touches the PC's own routes/DNS nor accidentally uses another
# interface on the same LAN. Everything is removed again on exit.
set -u
PORT=${1:-/dev/ttyACM0}
IF=espwifi0
NS=espwifitest
DIR=$(cd "$(dirname "$0")" && pwd)
TOOL="$DIR/esp_wifi_host.py"

[ "$(id -u)" = 0 ] || { echo "must run as root"; exit 1; }

LOG=$(mktemp)
DHCP_SCRIPT=$(mktemp)
PID=
cleanup() {
    [ -n "$PID" ] && kill "$PID" 2>/dev/null && wait "$PID" 2>/dev/null
    ip netns del "$NS" 2>/dev/null
    rm -f "$LOG" "$DHCP_SCRIPT"
}
trap cleanup EXIT

step() { echo; echo "=== $*"; }

step "starting TAP bridge on $PORT"
python3 -I -u "$TOOL" -p "$PORT" tap --ifname "$IF" >"$LOG" 2>&1 </dev/null &
PID=$!
for _ in $(seq 50); do ip link show "$IF" >/dev/null 2>&1 && break; sleep 0.1; done
if ! ip link show "$IF" >/dev/null 2>&1; then
    echo "TAP interface did not appear:"; cat "$LOG"; exit 1
fi
sleep 0.5
cat "$LOG"

ip netns add "$NS"
ip link set "$IF" netns "$NS"
ip -n "$NS" link set lo up
ip -n "$NS" link set "$IF" up
sleep 0.5
ip -n "$NS" link show "$IF"
if ! ip -n "$NS" link show "$IF" | grep -q LOWER_UP; then
    echo "no carrier: is the ESP32 connected to WiFi?"; exit 1
fi

step "DHCP"
cat >"$DHCP_SCRIPT" <<'EOS'
#!/bin/sh
case "$1" in
bound|renew)
    ip addr flush dev "$interface"
    ip addr add "$ip/${mask:-24}" dev "$interface"
    [ -n "$router" ] && ip route replace default via "${router%% *}" dev "$interface"
    echo "lease: ip=$ip/$mask router=$router dns=$dns"
    ;;
esac
EOS
chmod 755 "$DHCP_SCRIPT"
ip netns exec "$NS" busybox udhcpc -i "$IF" -f -q -n -t 5 -T 3 -s "$DHCP_SCRIPT" 2>&1 \
    || { echo "DHCP failed"; exit 1; }
ip -n "$NS" -4 addr show "$IF" | grep inet
GW=$(ip -n "$NS" route | awk '/^default/ {print $3}')

step "ping gateway $GW"
ip netns exec "$NS" ping -c 4 -W 2 "$GW"

step "ping 8.8.8.8 (internet)"
ip netns exec "$NS" ping -c 4 -W 2 8.8.8.8

# DNS isn't configured inside the namespace: resolve on the host, pin with --resolve
HOST=speed.cloudflare.com
ADDR=$(getent ahostsv4 "$HOST" | awk 'NR == 1 {print $1}')
if [ -n "$ADDR" ]; then
    step "TCP download 1 MB (https://$HOST)"
    ip netns exec "$NS" curl -s --max-time 90 --resolve "$HOST:443:$ADDR" -o /dev/null \
        -w 'received %{size_download} bytes in %{time_total} s = %{speed_download} B/s\n' \
        "https://$HOST/__down?bytes=1000000"
    step "TCP upload 300 kB"
    head -c 300000 /dev/urandom | ip netns exec "$NS" curl -s --max-time 90 \
        --resolve "$HOST:443:$ADDR" -o /dev/null --data-binary @- \
        -w 'sent %{size_upload} bytes in %{time_total} s = %{speed_upload} B/s\n' \
        "https://$HOST/__up"
fi

step "bridge log"
cat "$LOG"

kill "$PID" 2>/dev/null; wait "$PID" 2>/dev/null; PID=
step "bridge statistics"
python3 -I "$TOOL" -p "$PORT" stats
