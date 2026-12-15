#!/usr/bin/env bash
# xboxdrv creates a virtual evdev device without a /dev/input/by-id link.
set -euo pipefail
root_cmd=(wsl.exe -d "${WSL_DISTRO_NAME:?}" -u root --exec)
unit=chair-f310.service
if ! systemctl is-active --quiet "$unit"; then
    "${root_cmd[@]}" /usr/bin/systemd-run --collect --unit="$unit" \
        /usr/bin/xboxdrv --device-by-id 046d:c21d --type xbox360 \
        --mimic-xpad --no-extra-devices --silent
fi
shopt -s nullglob
for attempt in {1..30}; do
    pads=()
    for event in /sys/devices/virtual/input/input*/event*; do
        parent=${event%/*}
        if [[ $(<"$parent/id/vendor") == 045e && $(<"$parent/id/product") == 028e ]]; then
            pads+=("/dev/input/${event##*/}")
        fi
    done
    if [[ ${#pads[@]} == 1 && -c ${pads[0]} ]]; then break; fi
    sleep 0.2
done
if [[ ${#pads[@]} != 1 ]] || ! systemctl is-active --quiet "$unit"; then
    echo 'Expected one F310 virtual pad. Check journalctl -u chair-f310' >&2
    exit 1
fi
udevadm settle --timeout=5
if [[ ! -r ${pads[0]} ]]; then
    "${root_cmd[@]}" /usr/bin/setfacl -m "u:$(id -u):r" "${pads[0]}"
fi
devices=$(/opt/ros/humble/lib/joy/joy_enumerate_devices)
echo "$devices"
if [[ $(grep -Ec '^[[:space:]]*[0-9]+ *:' <<<"$devices") != 1 ]] ||
   ! grep -Eq '030000005e0400008e02.*true *: *true' <<<"$devices"; then
    echo 'Expected a single mapped X360 controller in SDL' >&2
    exit 1
fi
