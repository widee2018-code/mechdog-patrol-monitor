"""C1 스캔에서 정찰견 뒤를 따라오는 확인견(B·C) 찾기.

C1 을 A 등에 얹으면 뒤따르는 B·C 도 스캔에 찍힌다. 그대로 SLAM 에 넣으면 B·C 가 지나간 자리마다
가짜 벽이 쌓여 frontier 가 길을 막힌 것으로 본다. 그래서
1) 뒤쪽에 있는 작은 점 덩어리(뒤 배경보다 앞에 튀어나온 것)를 로봇견으로 보고
2) 그 칸은 SLAM 에 넣지 않고 (lidar_slam.Mapper 가 지움 → 양옆 배경으로 메워짐)
3) 위치는 대시보드로 보낸다 (dog 메시지, pos_src "c1").

BreezySLAM 없이 import 되게 따로 둔 파일 (tests/ci_smoke.py 가 바로 시험한다).

한계
- 줄이 일직선이면 C 는 B 에 가려 안 보인다 → 그때 C 위치는 허브의 마커 계산(pos_src "marker")을 쓴다.
- A 뒤에 선 사람·가는 기둥도 로봇견처럼 보일 수 있다. 지도에서는 빠지고(앞·옆에 있을 때 그려짐),
  허브는 실제로 연결된 적 없는 로봇견 이름의 c1 위치는 버린다.
"""

from __future__ import annotations

import math

ORDER = "ABC"   # 행렬 순서: 정찰견 A 뒤에 B, 그 뒤에 C


def names_behind(carrier: str | None) -> list[str]:
    """C1 을 얹은 개 뒤에 줄 서는 개 이름 (A → [B, C], B → [C])."""
    return list(ORDER[ORDER.index(carrier) + 1:]) if carrier in ORDER else []


def find_followers(bins: dict[int, tuple[float, float]], *, sector: float = 70, min_m: float = 0.15,
                   max_m: float = 2.5, max_width: float = 0.40, jump: float = 0.15, depth: float = 0.08,
                   pad: int = 1) -> tuple[list[tuple[float, float]], set[int]]:
    """뒤쪽 작은 덩어리 찾기.

    bins: lidar_slam.Mapper 의 1° 칸 {k: (각도 오차, 거리 mm)}. k = BreezySLAM 각도 (180 = 정면, 0 = 바로 뒤, 반시계 +).
    sector: 바로 뒤 ±이 각도 안만 봄. min_m·max_m: 거리 범위. max_width: 덩어리 양끝 사이 최대 폭 m.
    jump: 이웃 칸과 거리 차이가 이보다 크면 다른 물체. depth: 보이는 앞면 → 몸 가운데 m.
    반환: (로봇견 [(거리 m, 방향 °)] 가까운 순 — 방향은 정면 기준 반시계, 바로 뒤 = ±180,
           지울 칸 set — 덩어리 칸 + 양옆 pad 칸)
    """
    r = [None] * 360
    for k, (_, mm) in bins.items():
        r[k % 360] = mm / 1000

    def joined(i: int, j: int) -> bool:   # 칸 i 와 다음 점 j 가 같은 물체인가 (빈 칸 1개까지 건너뜀)
        return (j - i) % 360 <= 2 and abs(r[i] - r[j]) <= jump

    known = [k for k in range(360) if r[k] is not None]
    if len(known) < 3:
        return [], set()
    nxt = {k: known[(i + 1) % len(known)] for i, k in enumerate(known)}
    breaks = [k for k in known if not joined(k, nxt[k])]
    if not breaks:
        return [], set()   # 한 바퀴가 전부 이어짐 (둥근 방 한가운데 등): 덩어리 없음

    # 끊긴 곳 다음부터 한 바퀴 돌며 덩어리로 나눈다 (0°/359° 경계도 자연스럽게 이어짐)
    segs, cur = [], []
    start = nxt[breaks[0]]
    k = start
    while True:
        cur.append(k)
        if not joined(k, nxt[k]):
            segs.append(cur)
            cur = []
        k = nxt[k]
        if k == start:
            break
    if cur:
        segs.append(cur)

    def xy(k: int) -> tuple[float, float]:
        a = math.radians(k - 180)   # 정면 기준 반시계
        return r[k] * math.cos(a), r[k] * math.sin(a)

    def farther_or_empty(seg_end: int, step: int) -> bool:
        """덩어리 바깥 이웃(3칸 안)이 없거나 더 멀면 True = 배경 앞에 튀어나온 물체."""
        for d in range(1, 4):
            n = (seg_end + step * d) % 360
            if r[n] is not None:
                return r[n] > r[seg_end] + jump
        return True

    dogs, mask = [], set()
    for seg in segs:
        if len(seg) < 2:
            continue
        rs = [r[k] for k in seg]
        mean = sum(rs) / len(rs)
        if not (min_m <= mean <= max_m):
            continue
        (x0, y0), (x1, y1) = xy(seg[0]), xy(seg[-1])
        if math.hypot(x1 - x0, y1 - y0) > max_width:
            continue
        if not (farther_or_empty(seg[0], -1) and farther_or_empty(seg[-1], +1)):
            continue
        pts = [xy(k) for k in seg]
        cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        bearing = math.degrees(math.atan2(cy, cx))
        if abs(bearing) < 180 - sector:
            continue   # 뒤쪽이 아님
        dist = math.hypot(cx, cy) + depth
        dogs.append((dist, bearing))
        for k in range(seg[0] - pad, seg[0] + (seg[-1] - seg[0]) % 360 + pad + 1):
            mask.add(k % 360)
    dogs.sort()
    return dogs, mask


class Tracker:
    """찾은 점에 이름 붙이기. 직전 위치와 가까운 점은 같은 개, 새로 나타난 점은 가까운 순으로 B, C."""

    def __init__(self, names: list[str], gate: float = 0.35, keep: float = 1.5):
        self.names, self.gate, self.keep = names, gate, keep
        self.last: dict[str, tuple[float, float, float]] = {}   # 이름 → (x, y, 시각)

    def update(self, pts: list[tuple[float, float]], now: float) -> dict[str, tuple[float, float]]:
        """pts: 아레나 좌표, 정찰견에서 가까운 순. 반환: 이번에 보인 개만 {이름: (x, y)}."""
        free = list(range(len(pts)))
        out: dict[str, tuple[float, float]] = {}
        # 1) 직전 위치 이어 붙이기: (개, 점) 쌍을 가까운 순으로 (이름 순서대로 하면 B 가 C 의 점을 가로챔)
        pairs = sorted((math.hypot(p[0] - t[0], p[1] - t[1]), n, i)
                       for n, t in self.last.items() if n in self.names and now - t[2] <= self.keep
                       for i, p in enumerate(pts))
        for d, n, i in pairs:
            if d <= self.gate and n not in out and i in free:
                out[n] = pts[i]
                free.remove(i)
        for n in self.names:   # 2) 남은 이름에 남은 점을 가까운 순으로
            if n in out or not free:
                continue
            t = self.last.get(n)
            if t and now - t[2] <= self.keep:
                continue       # 잠깐 가려진 개 이름은 비워 둠 (다른 개로 잘못 붙지 않게)
            out[n] = pts[free.pop(0)]
        for n, (x, y) in out.items():
            self.last[n] = (x, y, now)
        return out
