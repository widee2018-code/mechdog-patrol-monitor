"""CI 코드 검사 (.github/workflows/code-check.yml). 로봇·C1·BreezySLAM 없이 몇 분 안에 끝나는 것만.

    python tests/ci_smoke.py            # 전부
    python tests/ci_smoke.py hub drive  # 고른 것만 (hub, sim, drive, followers, seen)

검사
- hub:   공개 주소(cf-connecting-ip)에서 미션·사이렌·촬영·/api/ingest 는 403, 공유기 안 /api/ingest 는 200, 미션이 안 바뀜
- sim:   brain/frontier_sim.py 창 없이 → "탐사 완료", 지도 95% 이상
- drive: brain/frontier_drive.Driver 를 시뮬레이터 세상에서 (실물 frontier_drive 와 같은 상태 기계)
         자동 탐사 완료 · 제자리에서 이어서 도는 각 ≤ 50° (45° 씩 쉬기) · --confirm 제안마다 y 로 완료 ·
         C1 에 안 보이는 상자가 있어도 초음파로 피해서 완료 (막혀서 목표 제외 0번)
- followers: brain/followers.py 를 가짜 C1 스캔으로. A 뒤 B·C 를 찾아 지도에서 빼고 이름이 유지되는지,
         벽·앞 물체는 안 빼는지. 허브가 C1 위치를 마커 계산보다 먼저 쓰고, 연결 안 된 개 이름은 버리는지
- seen:  frontier.limit_seen — C1 을 멀리(8 m) 본 지도라도 서 있던 자리 1.5 m 만 '본 곳'으로 치면
         탐사 계획이 C1 1.5 m 일 때와 같아야 함 (SLAM 은 멀리 보고 탐사는 가까이, 11-30)
실패하면 무엇이 틀렸는지 출력하고 종료 코드 1.
"""

from __future__ import annotations

import math
import os
import re
import subprocess
import sys
import tempfile
import time
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "brain"))
os.environ.setdefault("MPLBACKEND", "Agg")

FAILS: list[str] = []


def check(ok: bool, what: str) -> None:
    print(f"  {'✅' if ok else '❌'} {what}")
    if not ok:
        FAILS.append(what)


# ── hub ────────────────────────────────────────────────────────────

def test_hub() -> None:
    print("hub: 공개 주소에서 조작 막기")
    from fastapi.testclient import TestClient
    import server.app as hub

    pub = {"cf-connecting-ip": "203.0.113.7"}
    with TestClient(hub.app) as c:
        for path in ("/api/mission/start", "/api/mission/contain", "/api/mission/standby", "/api/alarm/ack", "/api/snapshot"):
            r = c.post(path, headers=pub, json={})
            check(r.status_code == 403, f"공개 {path} → {r.status_code} (403 이어야)")
        r = c.post("/api/ingest", headers=pub, json={"type": "mission", "from": "ci", "state": "EXPLORE"})
        check(r.status_code == 403, f"공개 /api/ingest → {r.status_code} (403 이어야)")
        check(c.get("/api/dogs").json()["mission"] == "STANDBY", "공개 ingest 뒤에도 미션 STANDBY")
        r = c.post("/api/ingest", json={"type": "event", "from": "ci", "level": "info", "text": "ci"})
        check(r.status_code == 200, f"공유기 안 /api/ingest → {r.status_code} (200 이어야)")
        pv, lv = c.get("/api/view", headers=pub).json(), c.get("/api/view").json()
        check(pv == {"public": True} and lv == {"public": False}, f"/api/view: 공개 {pv}, 공유기 안 {lv} (공개면 화면 버튼 회색)")


# ── frontier_sim ───────────────────────────────────────────────────

def test_sim() -> None:
    print("sim: frontier 시뮬레이터 (창 없이)")
    with tempfile.TemporaryDirectory() as out:
        p = subprocess.run([sys.executable, str(ROOT / "brain" / "frontier_sim.py"), "--no-window", "--out", out],
                           capture_output=True, text=True, timeout=300)
    m = re.search(r"탐사 완료: (\d+)초, 목표 (\d+)개.*지도 (\d+)%", p.stdout)
    check(p.returncode == 0, f"종료 코드 {p.returncode}" + (f"\n{p.stderr[-800:]}" if p.returncode else ""))
    check(bool(m), "\"탐사 완료\" 출력")
    if m:
        check(int(m.group(3)) >= 95, f"지도 {m.group(3)}% (95% 이상)")


# ── frontier_drive.Driver ──────────────────────────────────────────

def drive(confirm=False, boxes=(), seconds=1500.0, maxm=8.0):
    """실물과 같은 Driver 를 시뮬레이터 세상에서. boxes = C1 에 안 보이고 몸·초음파만 막는 상자 (x, y, w, h) m."""
    import numpy as np
    import frontier_sim as fs
    from frontier import Planner
    from frontier_drive import Driver

    world = fs.default_world()
    body = world.copy()
    for bx, by, w, h in boxes:
        body[int(by / fs.CELL):int((by + h) / fs.CELL), int(bx / fs.CELL):int((bx + w) / fs.CELL)] = True
    known = np.full((fs.MAP_PX, fs.MAP_PX), fs.UNKNOWN, np.uint8)
    lidar, rb = fs.Lidar(world, max_m=maxm), fs.Robot(world, *fs.START, 0.0)
    a = types.SimpleNamespace(   # frontier_drive.py 기본값과 같게
        settle=1.5, v_ms=0.057, reach=0.12, step=0.4, turn=40, walk_turn=20, k_turn=1.0, speed=90, stuck_sec=6,
        max_fails=3, confirm=confirm, turn_chunk=45, turn_pause=2.0, arc_deg=100, arc_room=0.7, arc_turn=30,
        sonar_mark=45, sonar_slow=40, sonar_slow_speed=60, sonar_stop=25, sonar_back=0.12, sonar_offset=0.15,
        sonar_width=0.1, sonar_keep=300)
    logs, t, dt = [], 0.0, 0.1
    drv = Driver(Planner(cell_m=fs.CELL, radius=0.15), a, log=lambda text, lv="info": logs.append(text))
    lidar.update(known, rb.x, rb.y, rb.th)
    drv.start(0)
    spin = max_spin = 0.0

    def sonar_cm():
        hx, hy = rb.x + 0.15 * math.cos(rb.th), rb.y + 0.15 * math.sin(rb.th)
        for d in np.arange(0.0, 3.0, 0.01):
            if body[int((hy + d * math.sin(rb.th)) / fs.CELL), int((hx + d * math.cos(rb.th)) / fs.CELL)]:
                return d * 100
        return 6142.0

    while t < seconds and drv.state not in ("done", "blocked"):
        if drv.state == "propose":
            drv.accept(t)
        cm = sonar_cm()
        v, left = drv.step(t, rb.x, rb.y, rb.th, lambda: known, front_cm=cm)
        if v > 0 and cm < 20:
            v = 0                                    # 펌웨어 STOP_CM
        dth = math.radians(13) * left / 40 * dt     # 실측 회전 13°/s (회전 값 40)
        rb.th += dth
        spin = spin + abs(dth) if (left and not v) else 0.0
        max_spin = max(max_spin, spin)
        s = 0.057 * v / 90 * dt                      # 실측 속도 0.057 m/s (속도 90)
        nx, ny = rb.x + s * math.cos(rb.th), rb.y + s * math.sin(rb.th)
        if not body[int(ny / fs.CELL), int(nx / fs.CELL)]:
            rb.x, rb.y = nx, ny
        lidar.update(known, rb.x, rb.y, rb.th)
        t += dt
    return t, drv, math.degrees(max_spin), logs


def test_drive() -> None:
    print("drive: frontier_drive.Driver (시뮬레이터 세상)")
    t0 = time.time()
    t, d, spin, _ = drive()
    check(d.state == "done", f"자동 탐사: {d.state}, {t:.0f} s, 목표 {d.goals}개 (done 이어야)")
    check(spin <= 50, f"제자리에서 이어서 돈 최대 {spin:.0f}° (50° 이하, 45° 씩 쉬기)")
    t, d, _, logs = drive(confirm=True, maxm=1.5)
    asks = sum("제안" in x and "→ y" in x for x in logs)
    check(d.state == "done" and asks >= 5, f"--confirm max 1.5 제안마다 y: {d.state}, {t:.0f} s, 제안 {asks}번")
    t, d, _, logs = drive(boxes=[(6.75, 5.75, 0.2, 0.5), (8.3, 5.5, 0.25, 0.3)])
    drops = sum("제외" in x for x in logs)
    sonar = sum("초음파 앞" in x for x in logs)
    check(d.state == "done" and drops == 0 and sonar > 0,
          f"C1 에 안 보이는 상자 2개: {d.state}, {t:.0f} s, 초음파 반응 {sonar}번, 목표 제외 {drops}번 (done·0 이어야)")
    print(f"  ({time.time() - t0:.0f} s)")


# ── followers (뒤따르는 B·C) ───────────────────────────────────────

def fake_scan(boxes, room=2.0, a=(0.0, 0.0, 0.0), noise=0.0):
    """정사각형 방(반 변 room m) + 상자들 [(x, y, 반 폭, 반 길이)] 을 A 위치·방향 a 에서 본 1° 칸 (lidar_slam.Mapper 형식)."""
    import random
    ax, ay, ah = a
    bins = {}
    for k in range(360):
        ang = math.radians(ah + k - 180)
        c, s_ = math.cos(ang), math.sin(ang)
        d = 0.05
        while d < 8:
            x, y = ax + d * c, ay + d * s_
            if abs(x) >= room or abs(y) >= room or any(abs(x - bx) <= hw and abs(y - by) <= hl for bx, by, hw, hl in boxes):
                break
            d += 0.005
        bins[k] = (0.0, (d + random.uniform(-noise, noise)) * 1000)
    return bins


def test_followers() -> None:
    print("followers: C1 스캔에서 뒤따르는 B·C 찾기")
    from followers import Tracker, find_followers, names_behind
    import random
    random.seed(1)

    check(names_behind("A") == ["B", "C"] and names_behind("B") == ["C"] and names_behind("C") == [], "줄 순서 A → B → C")
    # A (0,0) 동쪽(+x)을 봄. B 는 0.55 m 뒤 약간 왼쪽, C 는 1.2 m 뒤 오른쪽 (일직선이 아니라 둘 다 보임)
    B, C = (-0.55, 0.12, 0.08, 0.12), (-1.2, -0.25, 0.08, 0.12)
    bins = fake_scan([B, C], noise=0.01)
    dogs, mask = find_followers(bins)
    got = [(d * math.cos(math.radians(b)), d * math.sin(math.radians(b))) for d, b in dogs]
    check(len(dogs) == 2, f"B·C 2마리 찾음 ({len(dogs)}마리)")
    if len(got) == 2:
        eb = math.hypot(got[0][0] - B[0], got[0][1] - B[1])
        ec = math.hypot(got[1][0] - C[0], got[1][1] - C[1])
        check(eb < 0.12 and ec < 0.12, f"위치 오차 B {eb * 100:.0f} cm, C {ec * 100:.0f} cm (12 cm 안)")
    left = {k: v for k, v in bins.items() if k not in mask}
    close = [k for k, (_, mm) in left.items() if mm < 1800 and (k <= 70 or k >= 290)]
    check(not close, f"지운 뒤 뒤쪽에 방 벽(2 m)보다 가까운 점 {len(close)}개 (0 이어야)")
    front = [k for k in mask if 75 < k < 285]
    check(len(mask) < 60 and not front, f"지운 칸 {len(mask)}개, 뒤쪽 밖 {len(front)}개 (덩어리 근처만)")

    dogs, mask = find_followers(fake_scan([], a=(-1.6, 0.0, 0.0)))   # 벽에 등을 대고 섬 (뒤 벽 0.4 m)
    check(not dogs and not mask, f"뒤 벽 0.4 m: 개 {len(dogs)}마리, 지운 칸 {len(mask)} (0 이어야)")
    dogs, _ = find_followers(fake_scan([(0.6, 0.0, 0.08, 0.08)]))   # 앞 기둥
    check(not dogs, f"앞의 작은 기둥은 개로 안 봄 ({len(dogs)}마리)")
    wide = find_followers(fake_scan([(-0.7, 0.0, 0.08, 0.5)]))[0]   # 뒤에 1 m 폭 상자
    check(not wide, f"뒤의 1 m 폭 물체는 개로 안 봄 ({len(wide)}마리)")

    tr = Tracker(["B", "C"])
    t1 = tr.update([(-0.5, 0.0), (-1.1, 0.0)], 0.0)
    t2 = tr.update([(-0.95, 0.1)], 0.2)                              # B 가 가려져 C 만 보임
    t3 = tr.update([(-0.55, 0.05), (-0.9, 0.1)], 0.4)
    check(t1 == {"B": (-0.5, 0.0), "C": (-1.1, 0.0)} and t2 == {"C": (-0.95, 0.1)}
          and t3 == {"B": (-0.55, 0.05), "C": (-0.9, 0.1)}, f"이름 유지: {t1} / {t2} / {t3}")

    from fastapi.testclient import TestClient
    import server.app as hub
    with TestClient(hub.app) as c:
        ing = lambda m: c.post("/api/ingest", json=m)
        ing({"type": "dog", "from": "C", "pos_src": "c1", "x": 1.0, "y": 1.0, "heading_deg": 0})
        check("dog:C" not in hub.latest or "x" not in hub.latest["dog:C"], "연결 안 된 C 의 C1 위치는 버림")
        ing({"type": "dog", "from": "A", "x": 2.0, "y": 2.0, "heading_deg": 90})
        ing({"type": "dog", "from": "B", "front_cm": 50, "rssi": -50})
        ing({"type": "dog", "from": "B", "pos_src": "c1", "x": 2.0, "y": 1.4, "heading_deg": 90})
        ing({"type": "dog", "from": "B", "marker": [0.3, 20.0], "follow": "follow"})
        b = hub.latest["dog:B"]
        check(b.get("pos_src") == "c1" and b.get("y") == 1.4, f"C1 위치가 최신이면 마커 계산 안 씀 ({b.get('pos_src')}, y {b.get('y')})")
        time.sleep(hub.C1_POSE_FRESH + 0.1)
        ing({"type": "dog", "from": "A", "x": 2.0, "y": 2.0, "heading_deg": 90})
        ing({"type": "dog", "from": "B", "marker": [0.3, 0.0], "follow": "follow"})
        b = hub.latest["dog:B"]
        check(b.get("pos_src") == "marker", f"C1 위치가 끊기면 마커 계산으로 ({b.get('pos_src')})")


def test_seen() -> None:
    print("seen: SLAM 은 멀리, 탐사 계획은 서 있던 자리 1.5 m 안만")
    import numpy as np
    import frontier_sim as fs
    from frontier import Planner, limit_seen, stamp_seen
    world = fs.default_world()

    def plan(max_m, seen_m=None):
        known = np.full((fs.MAP_PX, fs.MAP_PX), fs.UNKNOWN, np.uint8)
        fs.Lidar(world, max_m=max_m).update(known, *fs.START, 0.0)
        if seen_m:
            seen = np.zeros_like(known)
            stamp_seen(seen, fs.START[0] * 1000, fs.START[1] * 1000, seen_m, fs.MAP_M)
            known = limit_seen(known, seen)
        return Planner(cell_m=fs.CELL, radius=0.15).plan(known, *fs.START, th=0.0)

    near, far, lim = plan(1.5), plan(8.0), plan(8.0, 1.5)
    d = lambda p: math.hypot(p.goal.x - fs.START[0], p.goal.y - fs.START[1]) if p.goal else None
    check(len(far.frontiers) > len(near.frontiers), f"C1 8 m 는 frontier {len(far.frontiers)}개, 1.5 m 는 {len(near.frontiers)}개 (멀리 보면 달라짐)")
    check(len(lim.frontiers) == len(near.frontiers) and lim.goal is not None and abs(d(lim) - d(near)) < 0.3,
          f"8 m + 본 곳 1.5 m: frontier {len(lim.frontiers)}개, 목표 {d(lim) and round(d(lim), 2)} m "
          f"(1.5 m 일 때 {len(near.frontiers)}개, {d(near) and round(d(near), 2)} m 와 같아야)")


TESTS = {"hub": test_hub, "sim": test_sim, "drive": test_drive, "followers": test_followers, "seen": test_seen}

if __name__ == "__main__":
    for name in sys.argv[1:] or list(TESTS):
        TESTS[name]()
    print("\n" + (f"실패 {len(FAILS)}개:\n  - " + "\n  - ".join(FAILS) if FAILS else "모두 통과"))
    sys.exit(1 if FAILS else 0)
