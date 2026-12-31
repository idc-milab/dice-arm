#!/bin/bash
# Run a command on the arm's Pi: pi.sh 'command'   (finds it by name, else by its network card)
A=$(dns-sd -t 1 -G v4 dice-arm.local 2>/dev/null | grep -oE '192\.168\.[0-9]+\.[0-9]+' | head -1)
[ -z "$A" ] && A=$(arp -an | grep -i 'e4:5f:1:bb:52:8b' | grep -oE '192\.168\.[0-9]+\.[0-9]+' | head -1)
exec ssh -i ~/.ssh/swarm_key -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=8 -o HostKeyAlias=dice-arm -o StrictHostKeyChecking=accept-new milab@${A:-192.168.56.169} "$@"
