"""Check the original recorder schema and motion in one selected recording."""
import csv
import hashlib
import math
from pathlib import Path
import sys

path = Path(sys.argv[1])
with path.open() as stream:
    reader = csv.DictReader(stream)
    assert reader.fieldnames == (
        'timestamp elapsed_time x y yaw linear_velocity angular_velocity'.split()
    )
    rows = [list(map(float, r.values())) for r in reader]
assert len(rows) > 1 and rows[-1][1] > 5
assert all(all(map(math.isfinite, row)) for row in rows)
assert all(abs(t - rows[0][0] - elapsed) < 2e-6 for t, elapsed, *_ in rows)
assert all(a[0] < b[0] for a, b in zip(rows, rows[1:]))
dist = sum(math.dist(a[2:4], b[2:4]) for a, b in zip(rows, rows[1:]))
turn = sum(abs(math.remainder(b[4] - a[4], 2*math.pi)) for a, b in zip(rows, rows[1:]))
assert dist > 0 and max(abs(r[5]) for r in rows) > 0
print(path.name, hashlib.sha256(path.read_bytes()).hexdigest())
print(f'{len(rows)} samples, {rows[-1][1]:.2f} sim s, {dist:.3f} m, {turn:.3f} rad absolute turn')
print(f'{sum(r[1] >= 5 for r in rows)} samples retained after 5 s')
print('Final row', rows[-1])
