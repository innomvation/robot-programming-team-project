#!/usr/bin/env bash
# 11/5 demo in the sim: ONE chopstick from the holder -> seat 1 (lay-down, side-on), with the scene made from
# config/environment.yaml (one holder). Runs TRIALS times (a fresh Webots each time, headless by default) and prints
# per trial: PASS/FAIL, placement error (cm), yaw error (deg), arm-link contacts, how far the other sticks in the cup
# moved (11-02 round cup, DEF NB1..) and finger contacts with the cup / other sticks; then a summary line.
# 11-02: side grasp from the round cup + roll-over lay-down (scripts/side_place.py pick / lay).
# Each trial = scripts/check_two_seats.sh with SEATS_RUN=1 HOLDERS_N=1 (about 4-5 min).
# usage: TRIALS=3 bash scripts/check_one_chopstick.sh
#        TS_ENV_CONFIG=/path/other.yaml TRIALS=1 bash scripts/check_one_chopstick.sh   (changed measurements)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
TRIALS=${TRIALS:-3}
BASE=${ONE_OUT:-/tmp/check_one_chopstick_$$}; mkdir -p "$BASE"
echo "config: ${TS_ENV_CONFIG:-$PKG/config/environment.yaml}   trials: $TRIALS   logs: $BASE"
for i in $(seq 1 $TRIALS); do
  D="$BASE/trial$i"; mkdir -p "$D"
  for try in 1 2 3; do   # retry only when the sim did not start (controllers not active), never after a real attempt
    SEATS_OUT="$D" SEATS_RUN=1 HOLDERS_N=1 PLACE=lay WEBOTS_WORLD=generated bash "$PKG/scripts/check_two_seats.sh" > "$D/run.txt" 2>&1
    grep -q 'FAIL: controllers not active' "$D/run.txt" || break
    echo "trial $i: sim did not start (controllers not active), restart $try" | tee -a "$BASE/summary.txt"; sleep 5
  done
  python3 -I - "$D/run.txt" "$i" <<'PY' | tee -a "$BASE/summary.txt"
import re, sys
t = open(sys.argv[1]).read()
g = lambda p, d='?': (re.search(p, t) or [None, d])[1]
res = g(r'RESULT -> (\w+)', 'NO RESULT')
err = g(r'seat 1: target=.*?error=([\d.]+) cm')
err_end = g(r'seat 1: at the end of the run .*?error=([\d.]+) cm')
yaw = g(r'yaw_error=([\d.]+)deg')
arm = g(r'arm-link contacts in the trip=(none|YES[^\n]*)')
tgt = g(r'seat 1: target=\(([^)]*)\)')
pick = g(r'chopstick after release x=([-\d.]+ y=[-\d.]+ z=[-\d.]+)')
nb = g(r'other sticks in the cup: max displacement until the grasp closed=([\d.]+ cm, whole run=[\d.]+ cm)', '-')
fh = g(r'finger contact with cup/other sticks: (\d+) samples', '-')
print('trial %s: %s  target=(%s)  placed %s  error=%s cm (end %s cm)  yaw_error=%s deg  arm_contacts=%s  others_moved=%s  finger_cup_others=%s' % (
    sys.argv[2], res, tgt, pick, err, err_end, yaw, arm, nb, fh))
PY
done
python3 -I - "$BASE/summary.txt" <<'PY'
import re, sys
L = [l for l in open(sys.argv[1]) if l.startswith('trial') and 'target=' in l]
ok = [l for l in L if ': PASS' in l]
e = [float(m) for l in ok for m in re.findall(r' error=([\d.]+) cm', l)]
y = [float(m) for l in ok for m in re.findall(r'yaw_error=([\d.]+) deg', l)]
s = 'SUMMARY: %d/%d PASS' % (len(ok), len(L))
if e:
    s += '  error %.1f..%.1f cm (mean %.2f)  yaw %.1f..%.1f deg' % (min(e), max(e), sum(e) / len(e), min(y), max(y))
print(s)
PY
