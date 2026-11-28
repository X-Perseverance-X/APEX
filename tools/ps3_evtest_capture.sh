#!/usr/bin/env bash
# Read-only PS3 controller input measurement on the Pi. Sends nothing to the
# robot; stops the PS3 gateway so nothing else turns input into motion.
#
#   bash ps3_evtest_capture.sh bt     # wireless (Bluetooth) controller
#   bash ps3_evtest_capture.sh usb    # same controller on a USB cable
#
# Phases: 30 s untouched, then L1 pressed and released three times, then Cross
# pressed and released three times. Prints one summary block to send back.
set -u
MODE="${1:-bt}"
OUT="/tmp/ps3cap-$MODE-$(date +%H%M%S)"
mkdir -p "$OUT"

echo "== APEX PS3 ölçümü ($MODE) $(date -Is)"
was_active=$(systemctl is-active apex-ps3-gateway 2>/dev/null)
was_enabled=$(systemctl is-enabled apex-ps3-gateway 2>/dev/null)
sudo systemctl stop apex-ps3-gateway 2>/dev/null
echo "gateway: önce active=$was_active enabled=$was_enabled, şimdi $(systemctl is-active apex-ps3-gateway 2>/dev/null)"
command -v evtest >/dev/null || sudo apt-get install -y evtest >/dev/null 2>&1
command -v evtest >/dev/null || { echo "HATA: evtest kurulamadı"; exit 1; }

# Pick the controller's main input device (not the motion-sensor device).
DEV=""
for ev in /sys/class/input/event*; do
  name=$(cat "$ev/device/name" 2>/dev/null)
  phys=$(cat "$ev/device/phys" 2>/dev/null)
  case "$name" in *PLAYSTATION*3*|*Sony*PLAYSTATION*) ;; *) continue ;; esac
  case "$name" in *Motion*) continue ;; esac
  if [ "$MODE" = usb ] && [[ "$phys" != usb-* ]]; then continue; fi
  if [ "$MODE" = bt ] && [[ "$phys" == usb-* ]]; then continue; fi
  DEV="/dev/input/$(basename "$ev")"
done
echo "--- giriş aygıtları"
grep -E '^N: Name=".*(PLAYSTATION|Sony|Controller)' -A3 /proc/bus/input/devices | grep -E '^(N|P|H):'
for js in /sys/class/input/js*; do [ -e "$js" ] && echo "$(basename "$js") -> $(cat "$js/device/name")"; done
[ -n "$DEV" ] || { echo "HATA: $MODE PS3 kolu bulunamadı"; exit 1; }
echo "ölçülen aygıt: $DEV ($(cat /sys/class/input/$(basename "$DEV")/device/name))"
[ "$MODE" = bt ] && bluetoothctl devices Connected 2>/dev/null | head -3

capture() {  # seconds, file, prompt
  echo
  echo ">>> $3"
  sudo timeout "$1" evtest "$DEV" > "$OUT/$2" 2>&1
}
# The controller's motion-sensor device streams continuously while the link is
# up; its rate shows whether it can serve as a link heartbeat.
MOT=""
for ev in /sys/class/input/event*; do
  name=$(cat "$ev/device/name" 2>/dev/null); phys=$(cat "$ev/device/phys" 2>/dev/null)
  case "$name" in *PLAYSTATION*3*Motion*|*Sony*Motion*) ;; *) continue ;; esac
  if [ "$MODE" = usb ] && [[ "$phys" != usb-* ]]; then continue; fi
  if [ "$MODE" = bt ] && [[ "$phys" == usb-* ]]; then continue; fi
  MOT="/dev/input/$(basename "$ev")"
done
echo "hareket sensörü aygıtı: ${MOT:-YOK}"
[ -n "$MOT" ] && (sudo timeout 30 evtest "$MOT" > "$OUT/motion_idle.txt" 2>&1 &)
capture 30 idle.txt     "30 s: KOLA HİÇ DOKUNMA (masada dursun)"
for s in 3 2 1; do echo "  L1 için hazırlan: $s"; sleep 1; done
capture 12 l1.txt       "12 s: L1'e 3 kez bas-bırak (her basış ~1 s tut)"
for s in 3 2 1; do echo "  Çarpı için hazırlan: $s"; sleep 1; done
capture 12 cross.txt    "12 s: ÇARPI'ya 3 kez bas-bırak (her basış ~1 s tut)"

summary() {  # file label
  awk -v L="$2" '
    /^Event:/ && /type 1 \(EV_KEY\)/ { match($0,/code [0-9]+ \([A-Z0-9_]+\)/); c=substr($0,RSTART+5,RLENGTH-5);
       v=$NF; key[c" v="v]++; nk++ }
    /^Event:/ && /type 3 \(EV_ABS\)/ { match($0,/code [0-9]+ \([A-Z0-9_]+\)/); c=substr($0,RSTART+5,RLENGTH-5);
       v=$NF+0; n[c]++; if(!(c in mn)||v<mn[c])mn[c]=v; if(!(c in mx)||v>mx[c])mx[c]=v; na++ }
    /SYN_DROPPED/ { drop++ }
    END { printf "[%s] key_olay=%d abs_olay=%d syn_dropped=%d\n", L, nk, na, drop+0;
          for (k in key) printf "  KEY %s x%d\n", k, key[k];
          for (c in n) printf "  ABS %s x%d min=%d max=%d\n", c, n[c], mn[c], mx[c] }' "$OUT/$1" | sort
}
echo
echo "===== GERİ GÖNDERİLECEK ÖZET ($MODE) ====="
grep -m1 '^Input device name' "$OUT/idle.txt"
grep -E 'Event code (304|305|307|308|310|311|312|313|314|315|316|317|318|544|545|546|547) ' "$OUT/idle.txt" | sed 's/^ *//' | tr '\n' ';' | cut -c1-600; echo
grep -E 'Event code [0-9] \(ABS_' -A3 "$OUT/idle.txt" | grep -E 'Event code|Value|Min|Max|Flat' | tr -s ' ' | tr '\n' ' ' | cut -c1-900; echo
summary idle.txt  "boşta 30 s"
summary l1.txt    "L1 x3"
summary cross.txt "Çarpı x3"
if [ -s "$OUT/motion_idle.txt" ]; then
  awk '/^Event:/ && !/SYN_/ {split($3,t,","); ts=t[1]+0; if(!f)f=ts; if(p && ts-p>g)g=ts-p; p=ts; n++}
       END {printf "[hareket sensörü boşta] olay=%d süre=%.1f s en_uzun_boşluk=%.3f s\n", n, p-f, g}' "$OUT/motion_idle.txt"
fi
awk '/^Event:/ && !/SYN_/ {split($3,t,","); ts=t[1]+0; if(p && ts-p>g)g=ts-p; p=ts; n++}
     END {printf "[ana aygıt boşta] olay=%d en_uzun_boşluk=%.3f s\n", n, g}' "$OUT/idle.txt"
echo "ham kayıtlar: $OUT"
echo "gateway hâlâ durdurulmuş: $(systemctl is-active apex-ps3-gateway 2>/dev/null)"
echo "===== ÖZET SONU ====="
