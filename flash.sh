#!/bin/bash
# Write Raspberry Pi OS Lite to a memory card. ERASES THE CARD. Usage: sudo flash.sh diskN SIZE_IN_BYTES
# The size must match what diskutil shows, so the wrong disk can't be erased by mistake.
set -euo pipefail
D=$1; S=$2; DIR=/Users/omer/code/milab/dice-arm/os; IMG=$(ls $DIR/*.img.xz)
[[ $D =~ ^disk[1-9][0-9]*$ ]] || exit 1
I=$(diskutil info $D); echo "$I" | grep -E 'Media Name|Disk Size|Protocol'
echo "$I" | grep -qE 'Protocol: +(Secure Digital|USB)' || { echo "not a memory card"; exit 1; }
[ "$(diskutil info -plist $D | plutil -extract Size raw -)" = "$S" ] || { echo "size does not match, stopping"; exit 1; }
(( S < 140000000000 )) || { echo "too big for a memory card"; exit 1; }
diskutil unmountDisk $D
XZ=$(command -v xz || echo /opt/homebrew/bin/xz)
N=$($XZ --robot -l "$IMG" | awk '/^totals/{print $5}'); echo "writing $((N/1000000)) MB"
$XZ -dc "$IMG" | dd of=/dev/r$D bs=4m status=progress; sync
echo "checking"; cmp <($XZ -dc "$IMG") <(dd if=/dev/r$D bs=4m count=$((N/4194304+1)) 2>/dev/null | head -c $N) && echo "CARD WRITTEN AND CHECKED"
diskutil mountDisk $D
