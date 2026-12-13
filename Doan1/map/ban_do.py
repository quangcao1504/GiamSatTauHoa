#!/usr/bin/env python3
"""Tao main/world.json.gz (ban do the gioi nen gon de nhung vao ESP32) tu world.json (GeoJSON).
Dung:  python tao_ban_do.py [world.json] [world.json.gz] [eps] [q] [dien_tich_toi_thieu]
  eps  : do don gian hoa duong bo bien theo do (mac dinh 0.05; lon hon = nho hon, tho hon)
  q    : do chia toa do, 20 nghia la 0.05 do (mac dinh 20)
  Viet Nam luon giu nguyen moi diem. Bo chau Nam Cuc."""
import gzip, json, math, sys

src = sys.argv[1] if len(sys.argv) > 1 else 'world.json'
dst = sys.argv[2] if len(sys.argv) > 2 else 'world.json.gz'
eps = float(sys.argv[3]) if len(sys.argv) > 3 else 0.05
q = int(sys.argv[4]) if len(sys.argv) > 4 else 20
min_area = float(sys.argv[5]) if len(sys.argv) > 5 else 0.01
d = json.load(open(src, encoding='utf-8'))

def rings_of(f):
    g = f['geometry']
    polys = [g['coordinates']] if g['type'] == 'Polygon' else g['coordinates'] if g['type'] == 'MultiPolygon' else []
    return [p[0] for p in polys]                         # chi lay vong ngoai

def dp(pts, e):                                          # Douglas-Peucker
    if len(pts) < 3 or e <= 0: return pts
    def dist(p, a, b):
        dx, dy = b[0]-a[0], b[1]-a[1]
        if dx == 0 and dy == 0: return math.hypot(p[0]-a[0], p[1]-a[1])
        t = max(0, min(1, ((p[0]-a[0])*dx + (p[1]-a[1])*dy) / (dx*dx + dy*dy)))
        return math.hypot(p[0]-(a[0]+t*dx), p[1]-(a[1]+t*dy))
    keep = [False]*len(pts); keep[0] = keep[-1] = True
    st = [(0, len(pts)-1)]
    while st:
        i, j = st.pop(); md, mi = 0, -1
        for k in range(i+1, j):
            v = dist(pts[k], pts[i], pts[j])
            if v > md: md, mi = v, k
        if md > e: keep[mi] = True; st += [(i, mi), (mi, j)]
    return [p for p, k in zip(pts, keep) if k]

def area(r):
    return abs(sum(r[i][0]*r[(i+1) % len(r)][1] - r[(i+1) % len(r)][0]*r[i][1] for i in range(len(r)))) / 2

rings, vn = [], []
for f in d['features']:
    is_vn = f['properties']['name'] == 'Vietnam'
    for r in rings_of(f):
        if max(p[1] for p in r) < -60: continue
        if not is_vn and area(r) < min_area: continue
        s = dp(r[:-1] if r[0] == r[-1] else r, 0 if is_vn else eps)
        if len(s) < 3: continue
        ints = [(round(p[0]*q), round(p[1]*q)) for p in s]
        flat = [ints[0][0], ints[0][1]]
        for a, b in zip(ints, ints[1:]): flat += [b[0]-a[0], b[1]-a[1]]
        if is_vn: vn.append(len(rings))
        rings.append(flat)
raw = json.dumps({"q": q, "vn": vn, "r": rings}, separators=(',', ':')).encode()
open(dst, 'wb').write(gzip.compress(raw, 9))
print(f'{len(rings)} vong, {len(raw)} byte JSON -> {dst}: {len(gzip.compress(raw, 9))} byte (gzip)')
