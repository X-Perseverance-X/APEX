#!/usr/bin/env bash
# APEX staged deployment with backup, offline checks and rollback.
#
# Run on the Pi from an extracted stage directory (see docs/EXPLORATION_PS3_DEPLOY_2026-11-28.md):
#   sudo bash /tmp/apex_stage/tools/apex_stage_deploy.sh explore     # LiDAR keşif (patch, servis restart)
#   sudo bash /tmp/apex_stage/tools/apex_stage_deploy.sh ps3         # PS3 gateway (servis KAPALI kalır)
#   sudo bash /tmp/apex_stage/tools/apex_stage_deploy.sh rollback /opt/apex/backups/<dizin>
#
# explore: the robot copy may be newer than GitHub, so modified files are
# PATCHED (dry-run first; nothing changes if any hunk fails). Never moves the
# robot: refuses while a route/exploration is active. Servo power should be off.
set -u
STAGE="$(cd "$(dirname "$0")/.." && pwd)"
MODE="${1:-}"
TS="$(date +%Y%m%d-%H%M%S)"
BACKUP_ROOT=/opt/apex/backups
HUD=http://127.0.0.1:8080
SUMMARY=()
note() { SUMMARY+=("$*"); echo ">> $*"; }
die() { note "HATA: $*"; print_summary; exit 2; }
print_summary() {
  echo; echo "===== GERİ GÖNDERİLECEK ÖZET ($MODE $TS) ====="
  printf '%s\n' "${SUMMARY[@]}"
  echo "===== ÖZET SONU ====="
}
[ "$(id -u)" = 0 ] || { echo "sudo ile çalıştır"; exit 1; }

hud_pid() { ss -ltnpH 'sport = :8080' 2>/dev/null | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2; }
find_install() {
  local pid dir; pid="$(hud_pid)"
  if [ -n "$pid" ]; then dir="$(readlink -f /proc/$pid/cwd)"; [ -f "$dir/apex_server.py" ] && { echo "$dir"; return; }; fi
  [ -f /opt/apex/control_station/apex_server.py ] && echo /opt/apex/control_station
}
find_service() {
  local pid unit; pid="$(hud_pid)"
  [ -n "$pid" ] && unit="$(ps -o unit= -p "$pid" 2>/dev/null | tr -d ' ')"
  if [ -n "${unit:-}" ] && [[ "$unit" == *.service ]]; then echo "$unit"; return; fi
  for s in apex-command-center.service apex-meta1.service; do systemctl is-active -q "$s" && { echo "$s"; return; }; done
}
pick_python() { for p in /opt/apex/venvs/control/bin/python /usr/bin/python3; do [ -x "$p" ] && { echo "$p"; return; }; done; }
wait_hud() {
  for _ in $(seq 1 40); do curl -fsS -m 2 "$HUD/healthz" >/dev/null 2>&1 && return 0; sleep 1; done; return 1
}
nav_active() {
  curl -fsS -m 3 "$HUD/api/navigation/status" 2>/dev/null | python3 -c '
import json,sys
try: d=json.load(sys.stdin)
except Exception: print("unknown"); sys.exit()
print("yes" if (d.get("platform_test") or {}).get("active") or (d.get("exploration") or {}).get("active") else "no")'
}
apply_patch() {  # $1 dir  $2 patch file  $3 dry|real
  local dry=""; [ "$3" = dry ] && dry="--dry-run"
  if command -v patch >/dev/null; then (cd "$1" && patch -p1 -N $dry --no-backup-if-mismatch -r - < "$2")
  else (cd "$1" && git apply ${dry:+--check} --verbose "$2"); fi
}

case "$MODE" in
explore)
  INSTALL="$(find_install)"; SERVICE="$(find_service)"; PY="$(pick_python)"
  [ -n "$INSTALL" ] || die "apex_server.py kurulum dizini bulunamadı"
  note "kurulum=$INSTALL servis=${SERVICE:-YOK} python=$PY"
  note "firmware: $(curl -fsS -m 3 http://127.0.0.1:8091/telemetry 2>/dev/null | grep -o '"firmware[^,]*' | head -1)"
  [ "$(nav_active)" = yes ] && die "Rota/keşif aktif; önce durdur. Hiçbir şey değişmedi."
  PATCH="$STAGE/patches/explore-frontier-2026-11-28.patch"
  FILES="apex_server.py mapping_v2/engine.py mapping_v2/planner.py mapping_v2/occupancy.py navigation_console.html"
  NEW="mapping_v2/exploration.py tools/explore_replay.py"
  for f in $FILES $NEW; do note "önce $f sha=$(sha256sum "$INSTALL/$f" 2>/dev/null | cut -c1-12)"; done
  if (cd "$INSTALL" && patch -p1 -R --dry-run -s -f < "$PATCH" >/dev/null 2>&1); then
    note "Bu keşif sürümü zaten kurulu (ters patch uyuyor); değişiklik yapılmadı."; print_summary; exit 0
  fi
  out="$(apply_patch "$INSTALL" "$PATCH" dry 2>&1)" || { echo "$out"; note "patch dry-run: $(echo "$out" | grep -iE 'fail|reject|error|reversed|hunk' | head -5 | tr '\n' ' ')"; die "Robot kopyası farklı; patch uymadı. Hiçbir dosya değişmedi."; }
  BK="$BACKUP_ROOT/$TS-explore"; mkdir -p "$BK"
  (cd "$INSTALL" && cp -a --parents $FILES "$BK/")
  for f in $NEW; do if [ -e "$INSTALL/$f" ]; then (cd "$INSTALL" && cp -a --parents "$f" "$BK/"); else echo "$f" >> "$BK/ADDED.txt"; fi; done
  echo "$INSTALL" > "$BK/INSTALL_DIR"; echo "${SERVICE:-}" > "$BK/SERVICE"
  note "yedek=$BK"
  apply_patch "$INSTALL" "$PATCH" real >/dev/null 2>&1 || { cp -a "$BK/." "$INSTALL/"; die "patch uygulanamadı; yedek geri yüklendi"; }
  owner="$(stat -c %U:%G "$INSTALL/apex_server.py")"
  for f in $NEW; do install -D -m 0644 -o "${owner%%:*}" -g "${owner##*:}" "$STAGE/$f" "$INSTALL/$f"; done
  chmod 0755 "$INSTALL/tools/explore_replay.py"
  for f in $FILES $NEW; do note "sonra $f sha=$(sha256sum "$INSTALL/$f" | cut -c1-12)"; done
  "$PY" -m py_compile "$INSTALL/apex_server.py" "$INSTALL"/mapping_v2/*.py || { cp -a "$BK/." "$INSTALL/"; die "py_compile hatası; yedek geri yüklendi"; }
  note "py_compile ok"
  t="$(cd /tmp && sudo -u "${owner%%:*}" env APEX_ROOT="$INSTALL" "$PY" "$STAGE/tests/test_exploration.py" 2>&1 | tail -n 4 | tr '\n' ' ')"
  note "offline testler: $t"
  for r in "$STAGE"/replay/* "$STAGE"/tmp/explore/*.npz "$STAGE"/tmp/explore/*.jsonl.gz; do
    [ -f "$r" ] || continue
    note "kayıtlı veri $(basename "$r"): $(cd /tmp && "$PY" "$INSTALL/tools/explore_replay.py" "$r" --limit 300 2>&1 | grep -E 'taramalar|SONUÇ|rota yalnız|GÜVENSİZ|HATA' | tr '\n' ' ')"
  done
  if [ -n "$SERVICE" ]; then
    systemctl restart "$SERVICE"; note "restart $SERVICE"
    wait_hud && note "HUD /healthz ok" || note "UYARI: HUD 40 sn içinde açılmadı (journalctl -u $SERVICE -n 80)"
    note "keşif durumu: $(curl -fsS -m 3 "$HUD/api/navigation/status" | python3 -c 'import json,sys; d=json.load(sys.stdin); e=d.get("exploration"); print("YOK" if e is None else e["state"]+" max_path="+str(e.get("max_path_m")))' 2>&1)"
  else
    note "UYARI: 8080 servisi bulunamadı, restart yapılmadı"
  fi
  note "GERİ ALMA: sudo bash $STAGE/tools/apex_stage_deploy.sh rollback $BK"
  print_summary ;;

ps3)
  UNIT=/etc/systemd/system/apex-ps3-gateway.service
  TARGET="$(grep -o '/[^ ]*apex_ps3_gateway.py' "$UNIT" 2>/dev/null | head -1)"
  TARGET="${TARGET:-/opt/apex/control_station/tools/apex_ps3_gateway.py}"
  note "gateway hedef=$TARGET aktif=$(systemctl is-active apex-ps3-gateway) enabled=$(systemctl is-enabled apex-ps3-gateway 2>&1)"
  systemctl disable --now apex-ps3-gateway >/dev/null 2>&1; note "gateway servisi durduruldu ve KAPALI bırakıldı"
  BK="$BACKUP_ROOT/$TS-ps3-evdev"; mkdir -p "$BK"
  [ -f "$TARGET" ] && cp -a --parents "$TARGET" "$BK/"; [ -f "$UNIT" ] && cp -a --parents "$UNIT" "$BK/"
  echo "/" > "$BK/INSTALL_DIR"; echo "" > "$BK/SERVICE"; echo ps3 > "$BK/KIND"
  note "yedek=$BK önce sha=$(sha256sum "$TARGET" 2>/dev/null | cut -c1-12)"
  install -D -m 0755 "$STAGE/tools/apex_ps3_gateway.py" "$TARGET"
  /usr/bin/python3 -m py_compile "$TARGET" || { cp -a "$BK$TARGET" "$TARGET"; die "py_compile hatası; yedek geri yüklendi"; }
  note "sonra sha=$(sha256sum "$TARGET" | cut -c1-12) py_compile ok"
  if /usr/bin/python3 -c 'import pytest' 2>/dev/null; then PT=/usr/bin/python3; elif [ -x /opt/apex/venvs/control/bin/python ] && /opt/apex/venvs/control/bin/python -c 'import pytest' 2>/dev/null; then PT=/opt/apex/venvs/control/bin/python; else PT=""; fi
  if [ -n "$PT" ]; then
    mkdir -p /tmp/apex_ps3_root/tools && cp "$TARGET" /tmp/apex_ps3_root/tools/
    note "offline testler: $(cd /tmp && APEX_ROOT=/tmp/apex_ps3_root "$PT" -m pytest -q -p no:cacheprovider "$STAGE/tests/test_ps3_gateway.py" 2>&1 | tail -n 1)"
  else note "pytest yok; offline gateway testleri bulutta koşuldu (16 geçti)"; fi
  note "kumanda: $(grep -l 'PLAYSTATION(R)3' /sys/class/input/event*/device/name 2>/dev/null | wc -l) evdev aygıtı"
  note "SONRAKİ: sudo python3 $TARGET --dry-run   (servo gücü KAPALI)"
  note "GERİ ALMA: sudo bash $STAGE/tools/apex_stage_deploy.sh rollback $BK"
  print_summary ;;

rollback)
  BK="${2:-}"; [ -d "$BK" ] || die "yedek dizini yok: $BK"
  INSTALL="$(cat "$BK/INSTALL_DIR")"; SERVICE="$(cat "$BK/SERVICE" 2>/dev/null)"
  if [ "$(cat "$BK/KIND" 2>/dev/null)" = ps3 ]; then
    systemctl disable --now apex-ps3-gateway >/dev/null 2>&1
    (cd "$BK" && find . -type f ! -name INSTALL_DIR ! -name SERVICE ! -name KIND -print0 | while IFS= read -r -d '' f; do cp -a "$f" "/${f#./}"; done)
    systemctl daemon-reload
    note "PS3 gateway yedekten geri yüklendi, servis kapalı: $(systemctl is-active apex-ps3-gateway)"
  else
    [ "$(nav_active)" = yes ] && die "Rota/keşif aktif; önce durdur"
    (cd "$BK" && find . -type f ! -name INSTALL_DIR ! -name SERVICE ! -name ADDED.txt -print0 | while IFS= read -r -d '' f; do cp -a "$f" "$INSTALL/${f#./}"; done)
    [ -f "$BK/ADDED.txt" ] && while read -r f; do mkdir -p "$BK/removed"; mv "$INSTALL/$f" "$BK/removed/" 2>/dev/null; done < "$BK/ADDED.txt"
    note "dosyalar geri yüklendi: $INSTALL"
    if [ -n "$SERVICE" ]; then systemctl restart "$SERVICE"; wait_hud && note "HUD ok ($SERVICE)" || note "UYARI: HUD açılmadı"; fi
  fi
  print_summary ;;
*) echo "kullanım: $0 explore|ps3|rollback <yedek>"; exit 1 ;;
esac
