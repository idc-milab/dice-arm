#!/bin/bash
# Run on the Mac once the new Pi is up: installs what the arm needs and copies the code.
set -e
H=milab@${1:-dice-arm.local}; O="-i $HOME/.ssh/swarm_key -o IdentitiesOnly=yes -o StrictHostKeyChecking=accept-new"
ssh $O $H 'cloud-init status --wait >/dev/null; hostname; cat /proc/device-tree/model; echo; df -h / | tail -1; rpicam-hello --list-cameras 2>&1 | head -8; lsusb; ls /dev/ttyACM* 2>/dev/null || true'
ssh $O $H 'sudo apt-get update -qq && sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends python3-picamera2 python3-opencv python3-serial python3-pip rsync >/dev/null && pip3 install -q --break-system-packages dynamixel-sdk && echo installed'
rsync -a -e "ssh $O" --exclude .venv --exclude os --exclude .git --exclude __pycache__ --exclude pi-logs "$(dirname "$0")/../" $H:dice-arm/
