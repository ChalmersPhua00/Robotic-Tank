#!/usr/bin/env bash
# Set up a fresh Raspberry Pi OS (Bookworm) install. Safe to run again at any time.
#   ./setup.sh              install, start the robot, and start it at every boot
#   ./setup.sh --no-start   the same, but start nothing until the next boot
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

[ "$(id -u)" -ne 0 ] || { echo "Run this as your normal user, not with sudo."; exit 1; }

echo "==> System packages"
missing=()
for p in python3-venv python3-picamera2 pigpiod curl iw network-manager dnsmasq-base; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || missing+=("$p")
done
if [ ${#missing[@]} -gt 0 ]; then
  sudo apt-get update
  sudo apt-get install -y --no-install-recommends "${missing[@]}"
fi

fetch_model() {  # name sha256 url
  local out="models/$1"
  if [ -f "$out" ] && echo "$2  $out" | sha256sum -c --quiet - 2>/dev/null; then return; fi
  curl -fL --retry 3 --silent --show-error -o "$out.part" "$3"
  echo "$2  $out.part" | sha256sum -c --quiet - || { rm -f "$out.part"; echo "Checksum mismatch: $1"; return 1; }
  mv "$out.part" "$out"
}

echo "==> Models and Python environment"
fetch_model face_detection_yunet_2023mar.onnx \
  8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4 \
  https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx &
model_job=$!

# The camera library only exists as an apt package, so the venv must see system packages.
# That is switched off while pip runs, so pip installs our own copy of everything it needs.
[ -x .venv/bin/python ] || python3 -m venv .venv
system_packages() { sed -i "s/^include-system-site-packages = .*/include-system-site-packages = $1/" .venv/pyvenv.cfg; }
trap 'system_packages true' EXIT
system_packages false
.venv/bin/pip install --disable-pip-version-check --retries 10 --timeout 60 -r requirements.txt
system_packages true
wait "$model_job"

echo "==> GPIO daemon"
sudo systemctl enable --now pigpiod

.venv/bin/python -c "import aiohttp, cv2, numpy, picamera2, pigpio; print('OpenCV', cv2.__version__, '/ numpy', numpy.__version__)"

echo "==> Shut down button"
rule=$(mktemp)
echo "$USER ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff" > "$rule"
sudo visudo -cqf "$rule"
sudo install -m 440 -o root -g root "$rule" /etc/sudoers.d/robotank
rm -f "$rule"

echo "==> Start at boot"
sudo tee /etc/systemd/system/robotank.service >/dev/null <<UNIT
[Unit]
Description=Robotic Tank
After=pigpiod.service
Requires=pigpiod.service

[Service]
User=$USER
WorkingDirectory=$PWD
ExecStart=$PWD/.venv/bin/python -m robotank
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
UNIT

echo "==> The robot's own Wi-Fi"
con=robotank-hotspot
if ! sudo nmcli connection show "$con" >/dev/null 2>&1; then
  sudo nmcli connection add type wifi con-name "$con" ifname ap0 ssid RoboTank autoconnect no \
    802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 \
    wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.pmf disable \
    wifi-sec.psk "$(python3 -c 'import secrets; print("".join(secrets.choice("abcdefghjkmnpqrstuvwxyz23456789") for _ in range(12)))')" \
    ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled >/dev/null
fi
conf=/etc/NetworkManager/conf.d/robotank.conf
if [ ! -f "$conf" ]; then
  printf '[device-robotank-ap]\nmatch-device=interface-name:ap0\nmanaged=0\n' | sudo tee "$conf" >/dev/null
  sudo nmcli general reload conf
fi
sudo install -m 755 -o root -g root system/robotank-hotspot /usr/local/sbin/robotank-hotspot
sudo tee /etc/systemd/system/robotank-hotspot.service >/dev/null <<UNIT
[Unit]
Description=Robotic Tank Wi-Fi network
After=NetworkManager.service
Requires=NetworkManager.service

[Service]
ExecStart=/usr/local/sbin/robotank-hotspot
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable robotank robotank-hotspot 2>/dev/null

if [ "${1:-}" != "--no-start" ]; then
  sudo systemctl restart robotank
  sudo systemctl start robotank-hotspot
fi

for _ in $(seq 20); do [ -f config.local.json ] && break; sleep 1; done
key=$(python3 -c "import json; print(json.load(open('config.local.json'))['access_key'])" 2>/dev/null || echo "?")
cat <<INFO

Ready. The robot starts by itself whenever the Pi boots. Run ./setup.sh again to see this.

  On the same network:     http://$(hostname).local:8080/?key=$key
  On the robot's Wi-Fi:    http://10.42.0.1:8080/?key=$key
      Network:  $(sudo nmcli -g 802-11-wireless.ssid connection show "$con")
      Password: $(sudo nmcli --show-secrets -g 802-11-wireless-security.psk connection show "$con")
INFO
