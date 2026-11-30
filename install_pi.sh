#!/usr/bin/env bash
# Run as the normal Pi user from this checkout, not as root.
set -euo pipefail
cd -- "$(dirname -- "$0")"
if [ "$(id -u)" -eq 0 ]; then
  echo 'Run bash install_pi.sh as your normal SSH user; it will use sudo as needed.' >&2
  exit 1
fi
project_dir="$(pwd -P)"
service_user="$(id -un)"
sudo apt-get update
sudo apt-get install -y python3-venv python3-numpy python3-opencv python3-serial v4l-utils
sudo usermod -aG video,dialout "$service_user"
python3 -m venv --system-site-packages .venv
.venv/bin/python -m unittest -q
service_file="$(mktemp)"
trap 'rm -f "$service_file"' EXIT
cat > "$service_file" <<EOF
[Unit]
Description=BinPilot camera and VEX control console
After=network.target

[Service]
Type=simple
User=$service_user
SupplementaryGroups=video dialout
WorkingDirectory=$project_dir
ExecStart="$project_dir/.venv/bin/python" -u "$project_dir/start_pi.py" --bind 0.0.0.0 --port 8767
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=5
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
EOF
sudo install -m 644 "$service_file" /etc/systemd/system/binpilot.service
sudo systemctl daemon-reload
sudo systemctl enable --now binpilot.service
sudo systemctl restart binpilot.service
sudo systemctl --no-pager --full status binpilot.service
echo 'Open http://bingo01.local:8767/ (or the Pi IP). Configured hardware starts automatic catching at boot. Use the web Stop button to disarm.'
