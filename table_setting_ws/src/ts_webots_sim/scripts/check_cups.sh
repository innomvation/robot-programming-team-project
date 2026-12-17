#!/usr/bin/env bash
# Paper-cup demo in the sim (2026-11-02, 11/5 demo): 3 cups mouth down in a 2-tier pyramid in the tray. Default
# (cups.count 1 / CUPS_N=1): only the top cup -> the cup spot of the one-person setting on the small table, mouth down;
# the other two must stay in the tray. CUPS_N=3: all three, one at a time. World from config/environment.yaml (scripts/gen_world.py, holder B3_type tray),
# sequence = scripts/cup_trip.sh (shared with the real runner scripts/run_cups.sh), plans = scripts/cups.py.
# TRIALS times, a fresh Webots each (headless). Per trial and cup: PASS/FAIL (on the table top, upright <= 10 deg,
# position error <= 2 cm to its target, inside the table, still), arm-link contacts, and how far the cups still in the
# tray moved while that cup was picked (pyramid disturbance). Then a summary line.
# usage: TRIALS=3 bash scripts/check_cups.sh          (ROS_DISTRO=jazzy|humble, matching ~/webots_ros2_ws/install and ~/limo_ws/install)
set +u
PKG=$(cd "$(dirname "$0")/.." && pwd)
if [ -z "${CUP_TRIAL:-}" ]; then
  TRIALS=${TRIALS:-3}
  BASE=${CUPS_OUT:-/tmp/check_cups_$$}; mkdir -p "$BASE"
  echo "config: ${TS_ENV_CONFIG:-$PKG/config/environment.yaml}   trials: $TRIALS   logs: $BASE"
  for i in $(seq 1 $TRIALS); do
    D="$BASE/trial$i"; mkdir -p "$D"
    for try in 1 2 3; do   # retry only when the sim did not start
      if CUP_TRIAL=$i CUPS_OUT="$D" bash "$PKG/scripts/check_cups.sh" > "$D/run.txt" 2>&1; then
        break
      fi
      if grep -q 'FAIL: controllers not active' "$D/run.txt" && [ "$try" -lt 3 ]; then
        echo "trial $i: sim did not start, restart $try"; sleep 5
        continue
      fi
      tail -20 "$D/run.txt"
      echo "FAIL: trial $i could not run"
      exit 1
    done
    grep -E '^(cup [0-9]: (PASS|FAIL)|cups left in the tray|arm-link contacts|TIMING|TRIAL|.*GRASP CHECK FAILED)' "$D/run.txt" | sed "s/^/trial $i: /" | tee -a "$BASE/summary.txt"
  done
  python3 -I - "$BASE/summary.txt" "$TRIALS" <<'PY'
import re, sys
L = open(sys.argv[1]).read().splitlines()
tr = [l for l in L if 'TRIAL ' in l]
ok = [l for l in tr if 'TRIAL PASS' in l]
cups = [l for l in L if re.search(r'cup \d: (PASS|FAIL)', l)]
e = [float(x) for l in cups if ': PASS' in l for x in re.findall(r'error=([\d.]+) cm', l)]
s = 'SUMMARY: %d/%d trials all cups PASS, cups %d/%d PASS' % (len(ok), len(tr), sum(': PASS' in l for l in cups), len(cups))
if e:
    s += ', position error %.1f..%.1f cm (mean %.2f)' % (min(e), max(e), sum(e) / len(e))
print(s)
sys.exit(0 if len(ok) == int(sys.argv[2]) else 1)
PY
  exit $?
fi

# ---- one trial
OUT=${CUPS_OUT:-/tmp/check_cups_one_$$}; mkdir -p "$OUT"
for setup in "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" "$HOME/webots_ros2_ws/install/setup.bash" "$HOME/limo_ws/install/setup.bash"; do
  [ -f "$setup" ] || { echo "FAIL: required ROS setup missing: $setup"; exit 1; }
  source "$setup" || { echo "FAIL: could not source ROS setup: $setup"; exit 1; }
done
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-99} WEBOTS_GUI=${WEBOTS_GUI:-0} WEBOTS_MODE=realtime ROBOT_MODE=sim TS_CLOCK=sim
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots}
eval "$(python3 -I "$PKG/scripts/env_config.py" shell)" || { echo "FAIL: config"; exit 1; }
case "$HOLDER_TYPE" in stand|tray) ;; *) echo "FAIL: config holder.B3_type is $HOLDER_TYPE, not stand/tray"; exit 1;; esac
WEBOTS_WORLD=$(python3 -I "$PKG/scripts/gen_world.py" --out "$OUT/world/limo_omx_env.wbt") || { echo "FAIL: gen_world"; exit 1; }
export WEBOTS_WORLD; echo "config: $ENV_CONFIG"; echo "world: $WEBOTS_WORLD"
python3 -I "$PKG/scripts/cups.py" check > "$OUT/plan.txt" 2>&1 || { cat "$OUT/plan.txt"; echo "FAIL: cups.py check"; exit 1; }
LIMO_Z=$LIMO_Z
source "$PKG/scripts/lay_trip.sh"; source "$PKG/scripts/cup_trip.sh"

setsid ros2 launch "$PKG/launch/test_launch.py" > "$OUT/launch.log" 2>&1 & LPID=$!
sleep 6
GRASP_LOG="$OUT/probe.csv" setsid "${WEBOTS_HOME}/webots-controller" --robot-name=grasp_probe "$PKG/controllers/grasp_probe/grasp_probe.py" > "$OUT/probe.log" 2>&1 & PPID_PROBE=$!
cleanup(){ kill -TERM -- -$PPID_PROBE 2>/dev/null; kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$PPID_PROBE 2>/dev/null; kill -KILL -- -$LPID 2>/dev/null; }
trap cleanup EXIT
for i in $(seq 1 60); do c=$(timeout 8 ros2 control list_controllers 2>/dev/null | grep -c active); [ "$c" -ge 4 ] && break; sleep 3; done
echo "controllers active: $c"; [ "$c" -ge 4 ] || { echo "FAIL: controllers not active"; tail -5 "$OUT/launch.log"; exit 1; }
sleep 3
read TX TY TYAW <<< "$(python3 -I -c "
import csv; r=[x for x in csv.DictReader(open('$OUT/probe.csv')) if x.get('table_x') not in (None,'','nan')][-1]
print(r['table_x'], r['table_y'], r['table_yaw_deg'])")"
echo "table pose (probe): x=$TX y=$TY yaw=$TYAW deg"
cup_task
sleep 2; T_END=$(clk)
CUP_MARKS="$CUP_MARKS" python3 -I - "$OUT/probe.csv" "$PKG/scripts" "$TX" "$TY" "$TYAW" "$T_END" $CUP_TIMES <<'PY' | tee "$OUT/result.txt"
import csv, math, sys
sys.path.insert(0, sys.argv[2]); import cups as cp; import contact_summary as cs
rows = list(csv.DictReader(open(sys.argv[1])))
f = lambda r, c: float(r[c])
at = lambda t: min(rows, key=lambda r: abs(float(r['t']) - float(t)))
tp = (float(sys.argv[3]), float(sys.argv[4]), math.radians(float(sys.argv[5])))
t_end = float(sys.argv[6]); T = [float(v) for v in sys.argv[7:]]
# 11-02 GUI run: /clock was gone at the end (Ros2Supervisor shut down) -> clk printed 0.000 and the check judged the
# FIRST probe sample (cup still on the stand, "error 42.8 cm") although the cup was on the cup spot. Use the last
# probe sample when the end time is missing or earlier than the task's own marks.
last_t = float(rows[-1]['t'])
if t_end <= 0 or t_end < max(T + [0.0]) or t_end > last_t + 1:
    print('note: end time %.3f unusable (no /clock?) -> last probe sample t=%.3f' % (t_end, last_t))
    t_end = last_t
tg = cp.targets(tp); top = cp._D['table_top']
n = cp.N_CUPS
nw = cp.N_WORLD
T += [0.0] * (4 * n - len(T))
ref = at(1.0)
allok = True
for kk in range(1, n + 1):
    t0, tl, tr, th = T[4 * (kk - 1): 4 * kk]
    c = 'cup%d_' % kk
    end = at(t_end)
    x, y, z, tilt = f(end, c + 'x'), f(end, c + 'y'), f(end, c + 'z'), f(end, c + 'tilt_deg')
    err = math.hypot(x - tg[kk][0], y - tg[kk][1])
    u, v = cp.to_base(x, y, tp)
    inside = abs(u) <= cp._D['table_depth'] / 2 and abs(v) <= cp._D['table_width'] / 2
    on_top = abs(z - top) <= 0.01
    still = True
    if tr:
        a = at(tr + 3)
        still = math.hypot(f(a, c + 'x') - x, f(a, c + 'y') - y) < 0.005
    # pyramid disturbance: cups still in the tray (j > k) from the start until this cup was lifted
    dist = 0.0
    if tl:
        for r in rows:
            if float(r['t']) > tl:
                break
            for j in range(kk + 1, nw + 1):
                cj = 'cup%d_' % j
                dist = max(dist, math.dist((f(r, cj + 'x'), f(r, cj + 'y'), f(r, cj + 'z')), (f(ref, cj + 'x'), f(ref, cj + 'y'), f(ref, cj + 'z'))))
    ok = bool(tr) and on_top and inside and tilt <= 10.0 and err <= 0.02 and still
    allok &= ok
    print(f"cup {kk}: {'PASS' if ok else 'FAIL'}  target=({tg[kk][0]:.3f},{tg[kk][1]:.3f})  end x={x:.4f} y={y:.4f} z={z:.4f}  error={err*100:.1f} cm"
          f"  tilt={tilt:.1f} deg  on_table={on_top and inside}  still={still}  released={bool(tr)}  pyramid_moved_while_picking={dist*100:.1f} cm")
if n < nw:   # cups that stay in the tray must not have moved by the end
    end = at(t_end)
    mv = max(math.dist((f(end, 'cup%d_x' % j), f(end, 'cup%d_y' % j), f(end, 'cup%d_z' % j)),
                       (f(ref, 'cup%d_x' % j), f(ref, 'cup%d_y' % j), f(ref, 'cup%d_z' % j))) for j in range(n + 1, nw + 1))
    print('cups left in the tray (%s): moved by the end %.1f cm -> %s' % (','.join(str(j) for j in range(n + 1, nw + 1)), mv * 100, 'OK' if mv < 0.005 else 'MOVED'))
    allok &= mv < 0.005
import os
mk = {}
for x in os.environ.get('CUP_MARKS', '').split():
    kk_, _, v = x.partition('=')
    try:
        mk[kk_] = float(v)      # a retried pick keeps its last marks
    except ValueError:
        pass
if 'start' in mk:
    e = mk.get('end', t_end) if mk.get('end', 0) > 0 else t_end
    seq = [('drive_in', 'start', 'pick1'), ('pick', 'pick1', 'carry1'), ('swing', 'carry1', 'swung1'),
           ('carry_drive', 'swung1', 'place1'), ('place', 'place1', 'up1')]
    parts = ['%s=%.1f' % (n, mk[b_] - mk[a_]) for n, a_, b_ in seq if a_ in mk and b_ in mk]
    if 'up1' in mk:
        parts.append('return=%.1f' % (e - mk['up%d' % n]) if ('up%d' % n) in mk else 'return=?')
    print('TIMING (sim s): total=%.1f  %s' % (e - mk['start'], '  '.join(parts)))
hit, desc = cs.arm_hits(rows, 0, t_end)
print('arm-link contacts (LIMO, table, tray, cups, floor): %s' % ('YES ' + desc if hit else 'none'))
allok &= not hit
print('TRIAL %s' % ('PASS' if allok else 'FAIL'))
PY
python3 -I "$PKG/scripts/contact_summary.py" "$OUT/probe.csv"
L="$OUT/launch.log"
echo "warnings: requested-position=$(grep -a -c 'requested position' $L) contact-points=$(grep -a -c 'deepest contact points' $L) errors=$(grep -a -c -i 'error' $L)"
echo "logs: $OUT"
