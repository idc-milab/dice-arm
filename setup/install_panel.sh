#!/bin/bash
# Run ON THE PI: makes the control page start with the Pi, at http://dice-arm.local . Moves nothing.
set -e
sudo tee /etc/systemd/system/dice-arm-panel.service >/dev/null <<U
[Unit]
Description=Dice arm control page
After=network.target
[Service]
User=milab
WorkingDirectory=/home/milab/dice-arm
ExecStart=/usr/bin/python3 -u panel.py --port 80
AmbientCapabilities=CAP_NET_BIND_SERVICE
Restart=always
RestartSec=3
[Install]
WantedBy=multi-user.target
U
sudo systemctl daemon-reload; sudo systemctl enable -q dice-arm-panel; sudo systemctl restart dice-arm-panel; sleep 3; systemctl is-active dice-arm-panel
