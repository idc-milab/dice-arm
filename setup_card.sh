#!/bin/bash
# Make the arm's Raspberry Pi card. ERASES THE CARD. Usage: bash setup_card.sh diskN SIZE_IN_BYTES
set -euo pipefail
cd "$(dirname "$0")"; D=$1; S=$2; IMG=os/os.img; SSID=milab_idc; KEY=$(cat ~/.ssh/swarm_key.pub)
[[ $D =~ ^disk[1-9][0-9]*$ ]] || exit 1
check() { local I; I=$(diskutil info "$D")
  echo "$I" | grep -qE 'Protocol: +(Secure Digital|USB)' && [ "$(diskutil info -plist "$D" | plutil -extract Size raw -)" = "$S" ] && (( S < 140000000000 )) || { echo "This is not the expected card. Stopping, nothing was written."; exit 1; }; }
check; diskutil info "$D" | grep -E 'Media Name|Disk Size'
echo; echo "This erases the card above and writes a new system for the arm."
while :; do
  read -rsp "1/2  Password of the Wi-Fi $SSID (nothing is shown while you type): " W; echo
  (( ${#W} >= 8 && ${#W} <= 63 )) && break; echo "A Wi-Fi password has 8 to 63 characters, try again."
done
PSK=$(printf %s "$W" | python3 -c 'import sys,hashlib;print(hashlib.pbkdf2_hmac("sha1",sys.stdin.buffer.read(),sys.argv[1].encode(),4096,32).hex())' "$SSID"); unset W
if grep -q "$PSK" ../backups/card16-bootfs-2024/firstrun.sh; then echo "     (same password that was saved on this card in 2024)"; fi
echo "2/2  Now the password of this Mac:"; sudo -v
check; diskutil unmountDisk "$D"
N=$(stat -f %z "$IMG"); echo "Writing $((N/1000000)) MB, a few minutes..."
sudo dd if="$IMG" of="/dev/r$D" bs=4m status=progress; sync
echo; echo "Checking what was written..."
# macOS opens the card's first partition right after writing and changes a few bytes there, so compare only the Linux partition here
P=545259520; sudo dd if="/dev/r$D" bs=4m skip=$((P/4194304)) count=$(((N-P)/4194304+1)) status=progress | head -c $((N-P)) | cmp - <(tail -c +$((P+1)) "$IMG") || { echo "THE CARD DID NOT KEEP THE DATA. Use another card."; exit 1; }
diskutil mountDisk "$D" >/dev/null || true
for i in $(seq 20); do B=$(diskutil info -plist "${D}s1" | plutil -extract MountPoint raw - 2>/dev/null || true); [ -n "$B" ] && break; sleep 1; done
[ -f "$B/user-data" ] || { echo "Could not open the card after writing."; exit 1; }
cat > "$B/user-data" <<U
#cloud-config
hostname: dice-arm
manage_etc_hosts: true
timezone: Asia/Jerusalem
ssh_pwauth: false
users:
- name: milab
  groups: users,adm,dialout,audio,netdev,video,plugdev,input,gpio,spi,i2c,render,sudo
  shell: /bin/bash
  lock_passwd: true
  sudo: ALL=(ALL) NOPASSWD:ALL
  ssh_authorized_keys:
  - $KEY
runcmd:
- [ rfkill, unblock, wifi ]
- [ systemctl, enable, --now, ssh ]
U
cat > "$B/network-config" <<U
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: true
      optional: true
  wifis:
    wlan0:
      dhcp4: true
      optional: true
      regulatory-domain: "IL"
      access-points:
        "$SSID":
          password: "$PSK"
U
touch "$B/ssh"; sync; diskutil eject "$D"
echo; echo "CARD READY - you can take it out"
