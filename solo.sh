#!/bin/bash
# Proof that the round runs on the Pi alone: wait, switch the Pi's network off, run, switch it on again. solo.sh DELAY_SECONDS ROUNDS
# Start it detached, so it doesn't depend on anyone being connected:  sudo systemd-run --unit=solo ~milab/dice-arm/solo.sh 60 1
D=${1:-60}; N=${2:-1}; cd /home/milab/dice-arm; L=solo-logs/$(date +%H%M%S); mkdir -p $L; chown -R milab solo-logs
exec >> $L/log.txt 2>&1
back() { nmcli radio wifi on; }; trap back EXIT
systemd-run --on-active=$((D + 90 * N + 120)) --unit=wifi-back-$$ nmcli radio wifi on      # in case this script dies
echo "$(date +%T) starting in $D s, $N round(s)"; sleep $D
nmcli radio wifi off; sleep 2
echo "$(date +%T) network off. Can the Pi reach anything?"; ip -brief addr | grep -v '^lo'; ping -c1 -W2 192.168.56.1 >/dev/null 2>&1 && echo "YES, network still works" || echo "no, the Pi is on its own"
for i in $(seq $N); do echo "$(date +%T) round $i"; sudo -u milab PACE=1.8 python3 final_run.py $L 2>/dev/null; echo "$(date +%T) round $i finished"; done
ping -c1 -W2 192.168.56.1 >/dev/null 2>&1 && echo "network came back during the run" || echo "still no network at the end of the run"
back; echo "$(date +%T) network on again"
