from collections import Counter
from pathlib import Path
import math

EXPECTED = [
    (19352, 12764, (2368, 5473, 4923), 1279, 0, 3.358),
    (19941, 13329, (3521, 4514, 5294), 2584, 0, 8.556),
    (15988, 7066, (3075, 1276, 2715), 2005, 0, 5.191),
]


def rows(name):
    return [l.split() for l in Path(name).read_text().splitlines() if l.strip()]


for i, (n, remaining, classes, n_area, ang, dist) in enumerate(EXPECTED, 1):
    orig = rows(f"data/point_cloud{i}.txt")
    data = rows(f"results/classification{i}.txt")
    area = rows(f"results/drivable_area{i}.txt")
    boxes = (((-.65,-.15),(.28,.82),(-.24,.25)),
              ((-.86,-.19),(-.78,-.25),(-.25,.33)))
    clusters = tuple(sum(all(lo <= float(p[k]) <= hi for k,(lo,hi) in enumerate(box))
                       for p in orig) for box in boxes)
    assert clusters == ((246,289),(261,275),(276,295))[i-1]
    assert len(orig) == n and len(data) == remaining and len(area) == n_area
    c = Counter(int(p[3]) for p in data)
    assert tuple(c[j] for j in range(3)) == classes
    assert all(0 <= float(p[0]) <= 30 and abs(float(p[1])) <= 10 for p in data)
    ground = Counter(tuple(p[:3]) for p in data if p[3] == '0')
    assert not (Counter(tuple(p) for p in area) - ground), "The area contains points not classified as ground."
    valid, a, d, xf, yf = map(float, rows(f"results/path{i}.txt")[0])
    assert valid == 1 and a == ang and abs(d - dist) < .001
    assert abs(xf - d * math.cos(math.radians(a))) < 2e-6
    assert abs(yf - d * math.sin(math.radians(a))) < 2e-6
    print(f"Cloud {i}: clusters, counts, classes, ground subset and path OK")

# Task 4: check timing measurement consistency
import csv
with open('results/times.csv', newline='') as f:
    times = list(csv.DictReader(f))
assert [int(l['cloud']) for l in times] == [1, 2, 3]
for l in times:
    t1,t2,t3,total = (float(l[k]) for k in ('t1_ms','t2_ms','t3_ms','total_ms'))
    assert all(math.isfinite(t) and t >= 0 for t in (t1,t2,t3,total))
    assert abs(t1+t2+t3-total) < 1e-5
    assert int(l['deadline_ok']) == int(total < 95)
print('Task 4: times, sum and deadline status OK')
