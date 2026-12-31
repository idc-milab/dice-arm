#!/bin/bash
# Full copy of the Pi's memory card to the Mac, then compare the copy with the card. Reads only; never writes to the card.
# Usage: sudo card.sh diskN
set -euo pipefail
D=$1; [[ $D =~ ^disk[0-9]+$ ]] || { echo "give a disk name like disk8"; exit 1; }
I=$(diskutil info $D); echo "$I" | grep -E 'Device / Media Name|Disk Size|Protocol|Removable Media'
echo "$I" | grep -qE 'Protocol: +Secure Digital' || { echo "$D is not a memory card, stopping"; exit 1; }
OUT=/Users/omer/code/milab/backups/omx2-pi-card-2026-12-31.img
[ -e "$OUT" ] && { echo "$OUT already exists"; exit 1; }
B=$(diskutil info -plist $D | plutil -extract Size raw -)
A=$(df -k /Users | awk 'END{print $4*1024}'); (( A > B + 20000000000 )) || { echo "not enough space"; exit 1; }
diskutil unmountDisk $D
echo "copying $((B/1000000000)) GB ..."; dd if=/dev/r$D bs=4m status=progress | tee "$OUT" | shasum -a 256 > /tmp/card.sum
echo "checking the card against the copy ..."; dd if=/dev/r$D bs=4m status=progress | cmp - "$OUT" && echo "COPY IS IDENTICAL"
chown omer "$OUT"; chmod 400 "$OUT"; cat /tmp/card.sum; ls -l "$OUT"
