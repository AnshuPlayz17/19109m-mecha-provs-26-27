#!/bin/sh
# Once, from the laptop, with the Pi on and on the same internet Wi-Fi: sh tools/air/setup.sh
set -e
cd "$(dirname "$0")/../.."
. tools/air/connect.sh
tar cz -C tools/air listen.py -C .. replay.html | robot "$ROBOT" "mkdir -p air && tar xz -C air"
robot -t "$ROBOT" '
set -e
cd ~/air
echo "Installing (a few minutes)..."
[ -x venv/bin/python ] || python3 -m venv venv
venv/bin/pip install -q pros-cli "sentry-sdk<2" "setuptools<80" # pros-cli 3.5.6 breaks with newer ones
printf "[Unit]\nDescription=Robot runs\n[Service]\nUser=%s\nExecStart=%s/venv/bin/python %s/listen.py\nRestart=always\nRestartSec=3\n[Install]\nWantedBy=multi-user.target\n" \
	"$(id -un)" "$PWD" "$PWD" | sudo tee /etc/systemd/system/robot-runs.service >/dev/null
venv/bin/pros --version
sudo systemctl daemon-reload
sudo systemctl enable robot-runs
sudo systemctl restart robot-runs
echo "Ready: open http://$(hostname).local:8000"
'
