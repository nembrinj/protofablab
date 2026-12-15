#!/usr/bin/env bash
# On the robot, once, with sudo, at the robot: let it join the phone's hotspot as
# well as ProFab, whichever it hears best. It asks for the hotspot's name and
# password, and keeps them only on the robot.
#
#   sudo ~/group105_ws/robot/wifi.sh
#
# The robot takes the address each network gives it (DHCP); a fixed address in
# its settings is kept. The new settings take effect at once: unless you type
# yes within 2 minutes, from the same connection, it goes back to the old ones by
# itself (also when the connection drops).
set -euo pipefail

config=/etc/netplan/50-cloud-init.yaml
backup=/root/50-cloud-init.yaml.before-group105
cloud_init_off=/etc/cloud/cloud.cfg.d/99-group105-network.cfg

if [[ $EUID -ne 0 ]]; then
    echo 'Run it with sudo.' >&2
    exit 1
fi
if [[ ! -f "$config" ]]; then
    echo "No $config: the Wi-Fi is set up some other way; set it by hand." >&2
    exit 1
fi

read -r -p 'Hotspot name (as the phone shows it): ' hotspot_name
read -r -s -p 'Hotspot password: ' hotspot_password
echo
if [[ -z "$hotspot_name" || ${#hotspot_password} -lt 8 ]]; then
    echo 'A name, and a password of at least 8 characters.' >&2
    exit 1
fi

new="$(mktemp -d)"
trap 'rm -rf "$new"' EXIT
mkdir -p "$new/etc/netplan"
# The Wi-Fi's settings, with the hotspot added: addresses from the network
# (DHCP) as well as the fixed one, and no fixed router, which only ProFab has.
HOTSPOT_NAME="$hotspot_name" HOTSPOT_PASSWORD="$hotspot_password" python3 - "$config" \
        "$new/etc/netplan/50-cloud-init.yaml" <<'PYTHON'
import os
import sys

import yaml

source, target = sys.argv[1:]
with open(source) as file:
    config = yaml.safe_load(file)
wifis = config['network'].get('wifis', {})
if len(wifis) != 1:
    sys.exit(f'Expected one Wi-Fi interface in {source}, found {len(wifis)}: set it by hand.')
wifi = next(iter(wifis.values()))
wifi.setdefault('access-points', {})[os.environ['HOTSPOT_NAME']] = {
    'password': os.environ['HOTSPOT_PASSWORD']}
wifi['dhcp4'] = True
wifi.pop('gateway4', None)
routes = [route for route in wifi.get('routes', [])
          if route.get('to') not in ('default', '0.0.0.0/0')]
if routes:
    wifi['routes'] = routes
else:
    wifi.pop('routes', None)
with open(target, 'w') as file:
    yaml.safe_dump(config, file, default_flow_style=False, sort_keys=False)
PYTHON
chmod 600 "$new/etc/netplan/50-cloud-init.yaml"
netplan generate --root-dir "$new"

echo 'The Wi-Fi interface, as it will be (passwords left out):'
python3 -c '
import sys, yaml
config = yaml.safe_load(open(sys.argv[1]))
for wifi in config["network"]["wifis"].values():
    print("  networks:", ", ".join(wifi["access-points"]))
    print("  fixed addresses:", ", ".join(wifi.get("addresses", [])) or "none")
    print("  addresses from the network (DHCP):", wifi.get("dhcp4"))
' "$new/etc/netplan/50-cloud-init.yaml"

[[ -f "$backup" ]] || cp -p "$config" "$backup"
cp -p "$config" "$new/before.yaml"
# Not netplan try: it puts the new file next to the old one, and the old one wins.
# From here on nothing may stop the script before it has kept or undone the change:
# not an error, nor the ssh connection dropping.
set +e
trap '' HUP PIPE INT
# cloud-init writes the settings at boot from its own copy: from now on it must not.
echo 'network: {config: disabled}' > "$cloud_init_off"
install -m 600 "$new/etc/netplan/50-cloud-init.yaml" "$config"
netplan apply
answer=""
read -r -t 120 -p 'Is the robot still reachable from here? Type yes within 2 minutes: ' answer
if [[ "$answer" != yes ]]; then
    install -m 600 "$new/before.yaml" "$config"
    rm -f "$cloud_init_off"
    netplan apply
    echo 'Not kept: the robot is back on the old settings.' >&2
    exit 1
fi
echo "Kept. The old settings are in $backup."
