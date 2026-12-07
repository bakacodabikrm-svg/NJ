#!/bin/bash
# Dedicated data cable. Keep Wi-Fi and its default route untouched.
set -euo pipefail
name=mango-f407
if nmcli -g connection.uuid connection show id "$name" >/dev/null 2>&1; then
    test "$(nmcli -g connection.interface-name connection show id "$name")" = eth0
else
    sudo nmcli connection add type ethernet ifname eth0 con-name "$name" connection.autoconnect no \
        ipv4.method manual ipv4.addresses 192.168.127.10/24 ipv4.never-default yes ipv6.method disabled
fi
profile=$(nmcli -g connection.uuid connection show id "$name")
sudo nmcli connection modify uuid "$profile" connection.autoconnect yes connection.autoconnect-priority 100 \
    ipv4.method manual ipv4.addresses 192.168.127.10/24 ipv4.gateway "" ipv4.never-default yes \
    ipv4.routes "192.168.127.11/32" ipv6.method disabled
if [[ $(cat /sys/class/net/eth0/carrier 2>/dev/null || true) == 1 ]]; then
    sudo nmcli -w 10 connection up uuid "$profile" ifname eth0
fi
nmcli -g connection.id,connection.interface-name,connection.autoconnect,ipv4.addresses,ipv4.routes,ipv4.never-default \
    connection show uuid "$profile"
