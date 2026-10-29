#!/usr/bin/env python3
"""Summarise arm-contact columns of a grasp_probe CSV.

usage: contact_summary.py probe.csv [t_from [t_to]]
Prints one line: for each column, the number of 50 ms samples with contact (>0) and the max points.
An arm link touching the LIMO body, table or holder is a collision the real arm would also have.
arm_chop is reported separately (gripper palm touching the held stick can be fine).
"""
import csv
import sys

COLS = ['arm_limo', 'arm_table', 'arm_holder', 'arm_chop', 'arm_self', 'arm_floor', 'arm_unknown',
        'fing_table', 'fing_holder', 'fing_chop', 'fing_floor', 'fing_unknown']
rows = list(csv.DictReader(open(sys.argv[1])))
t0 = float(sys.argv[2]) if len(sys.argv) > 2 else -1e9
t1 = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
rows = [r for r in rows if t0 <= float(r['t']) <= t1 and 'arm_limo' in r]
if not rows:
    print('arm contacts: no data (probe without contact columns?)')
    sys.exit(0)
parts = []
for c in COLS:
    v = [int(r.get(c) or 0) for r in rows]
    n = sum(1 for x in v if x > 0)
    parts.append('%s=%d(max %d)' % (c, n, max(v)))
g = lambda r, c: int(r.get(c) or 0)
arm_bad = sum(1 for r in rows if any(g(r, c) for c in COLS[:7] if c != 'arm_chop'))
fin_bad = sum(1 for r in rows if any(g(r, c) for c in ('fing_table', 'fing_floor', 'fing_unknown')))
print('arm contacts (samples, max points): ' + ' '.join(parts)
      + '  -> ARM_COLLISION=%s FINGER_HITS_TABLE_OR_OTHER=%s' % ('YES' if arm_bad else 'no', 'YES' if fin_bad else 'no'))
