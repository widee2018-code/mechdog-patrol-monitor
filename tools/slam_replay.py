"""녹화한 C1 스캔(frontier_drive.py / lidar_slam.py --record)을 설정을 바꿔 SLAM 으로 다시 돌린다.

실물에서 벽이 두 겹으로 찍히는 등 SLAM 위치가 틀어졌을 때, 같은 실제 데이터로 설정마다 결과를 비교하려고 만든 도구.
처리는 실행 때와 같다 (lidar_slam.rev_bins → followers 빼기 → scan_array → BreezySLAM RMHC).

    python tools/slam_replay.py maps/drive_20261130_231000.jsonl.gz                 # 녹화 때 설정 그대로 1번
    python tools/slam_replay.py maps/drive_....jsonl.gz --odom                       # + 보낸 명령으로 이동량 추정
    python tools/slam_replay.py maps/drive_....jsonl.gz --hole 300 --max 3 --sigma-xy 40 --sigma-theta 6
    python tools/slam_replay.py maps/drive_....jsonl.gz --compare                    # 여러 설정을 한 번에 → 그림 한 장 + 표

결과: 녹화 파일 옆에 <이름>_replay.png (또는 _compare.png). 표의 '서서 튐' = 명령이 0 인데 위치가
5 cm 또는 5° 넘게 바뀐 횟수 (두 겹 벽의 원인), '이동' = 계산된 경로 길이.

이동량 추정 (--odom): 보낸 속도·회전 × 실측 (속도 90 → 0.057 m/s, 회전 40 → 13°/s).
초음파가 20 cm 안이면 펌웨어가 전진을 막으므로 전진 0 으로 본다. BreezySLAM 이 이 이동량을 출발점으로 둘레를 찾는다.
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "brain"))
sys.path.insert(0, str(ROOT / "tools"))
from lidar_slam import MIN_POINTS, RMHC_SLAM, Laser, odom_change, rev_bins, scan_array  # noqa: E402
from followers import find_followers, names_behind  # noqa: E402


def load(path: str) -> tuple[dict, list[dict]]:
    meta, rows = {}, []
    try:
        with gzip.open(path, "rt", encoding="utf-8") as f:
            for line in f:
                try:
                    o = json.loads(line)
                except json.JSONDecodeError:
                    break                  # 마지막 줄이 반만 써짐
                if "meta" in o:
                    meta = o["meta"]
                else:
                    rows.append(o)
    except (EOFError, OSError) as e:       # 압축이 닫히기 전에 복사됨 (녹화 중 scp, 전원 꺼짐 등): 읽은 데까지만
        print(f"주의: 녹화 끝이 잘림 ({type(e).__name__}) → 앞의 {len(rows)}바퀴만 씀. 다음엔 q 로 끝낸 뒤 복사")
    return meta, rows


def replay(meta: dict, rows: list[dict], cfg: dict) -> dict:
    map_px, map_m = int(meta.get("map_px", 600)), float(meta.get("map_m", 12.0))
    max_mm, hole = cfg["max"] * 1000, cfg["hole"]
    no_det = int(max(max_mm - hole / 2, hole / 2 + 100))
    slam = RMHC_SLAM(Laser(360, 10, 360, no_det), map_px, map_m, map_quality=cfg["quality"], hole_width_mm=hole,
                     random_seed=cfg["seed"], sigma_xy_mm=cfg["sigma_xy"], sigma_theta_degrees=cfg["sigma_theta"])
    speed_ref, turn_ref = float(meta.get("speed", 90) or 90), 40.0
    path, jumps, t_prev, used = [], [], None, 0
    for r in rows:
        if r.get("skip"):
            continue
        bins = rev_bins([(a, mm / 1000) for a, mm in r["rev"]], cfg["flip"])
        if len(bins) < MIN_POINTS:
            continue
        if cfg["followers"]:
            _, mask = find_followers(bins, max_m=min(2.5, max_mm / 1000))
            for k in mask:
                bins.pop(k, None)
        dist = scan_array(bins, max_mm)
        dt = (r["t"] - t_prev) if t_prev is not None else 0.0
        t_prev = r["t"]
        v, left = r.get("cmd") or (0, 0)
        pc = (odom_change((v, left), r.get("front"), dt, cfg["v_ms"], speed_ref, cfg["w_dps"], turn_ref)
              if cfg["odom"] else None)     # frontier_drive 실행 때와 같은 계산
        on = True if cfg["map_moving"] or r.get("map_on") is None else bool(r["map_on"])
        slam.update(dist, pc, should_update_map=on)
        x, y, th = slam.getpos()
        if path and (v, left) == (0, 0):
            px, py, pth = path[-1]
            dth = abs((th - pth + 180) % 360 - 180)
            if math.hypot(x - px, y - py) > 50 or dth > 5:
                jumps.append((x, y))
        path.append((x, y, th))
        used += 1
    m = bytearray(map_px * map_px)
    slam.getmap(m)
    grid = np.frombuffer(bytes(m), np.uint8).reshape(map_px, map_px)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])) / 1000
    return {"grid": grid, "path": path, "jumps": jumps, "length_m": length, "updates": used,
            "walls": int((grid < 60).sum()), "map_px": map_px, "map_m": map_m}


def draw(ax, res: dict, title: str) -> None:
    from lidar_slam import crop, mm_to_px
    g, px, mm = res["grid"], res["map_px"], res["map_m"]
    ax.imshow(g, cmap="gray", origin="lower", vmin=0, vmax=255)
    if res["path"]:
        xs = [mm_to_px(p[0], px, mm) for p in res["path"]]
        ys = [mm_to_px(p[1], px, mm) for p in res["path"]]
        ax.plot(xs, ys, "-", color="#2f9bff", lw=1.2)
    for jx, jy in res["jumps"]:
        ax.plot(mm_to_px(jx, px, mm), mm_to_px(jy, px, mm), "o", color="#ff4d4d", ms=4)
    rs, cs = crop(g)
    ax.set_xlim(cs.start or 0, cs.stop or px)
    ax.set_ylim(rs.start or 0, rs.stop or px)
    ax.set_title(title, fontsize=8)
    ax.set_xticks([]); ax.set_yticks([])


def main() -> None:
    ap = argparse.ArgumentParser(description="녹화한 C1 스캔으로 SLAM 다시 돌리기 (설정 비교)")
    ap.add_argument("file", help="frontier_drive/lidar_slam --record 로 만든 .jsonl.gz")
    ap.add_argument("--max", type=float, help="거리 제한 m (기본: 녹화 때 값)")
    ap.add_argument("--hole", type=int, help="벽 두께 mm (기본: 녹화 때 값)")
    ap.add_argument("--quality", type=int, help="한 번에 지도를 바꾸는 세기 (기본: 녹화 때 값)")
    ap.add_argument("--sigma-xy", type=float, default=100, help="위치 찾는 범위 mm (BreezySLAM 기본 100)")
    ap.add_argument("--sigma-theta", type=float, default=20, help="방향 찾는 범위 ° (BreezySLAM 기본 20)")
    ap.add_argument("--odom", action="store_true", help="보낸 명령으로 이동량을 추정해 출발점으로 (기본: 녹화 때 켰으면 켬)")
    ap.add_argument("--no-odom", action="store_true", help="이동량 끄기")
    ap.add_argument("--v-ms", type=float, default=0.057, help="속도 90 일 때 m/s (실측)")
    ap.add_argument("--w-dps", type=float, default=13.0, help="회전 40 일 때 °/s (실측)")
    ap.add_argument("--map-moving", action="store_true", help="움직일 때도 지도에 그림 (기본: 녹화 때처럼)")
    ap.add_argument("--no-followers", action="store_true", help="뒤따르는 개 빼기 끄기")
    ap.add_argument("--seed", type=int, default=1, help="RMHC 난수 (설정끼리 공정하게 비교하려고 고정)")
    ap.add_argument("--compare", action="store_true", help="여러 설정을 한 번에 돌려 그림 한 장 + 표")
    a = ap.parse_args()

    meta, rows = load(a.file)
    if not rows:
        sys.exit("녹화에 스캔이 없음")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    for f in ("AppleGothic", "NanumGothic", "Noto Sans CJK KR"):
        if any(f == x.name for x in matplotlib.font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = f
            break
    plt.rcParams["axes.unicode_minus"] = False
    rec_odom = "no_odom" in meta and not meta["no_odom"]      # 11-30 이후 녹화: 실행 때 이동량을 썼는지
    base = {"max": a.max or float(meta.get("slam_max") or meta.get("max", 8.0)), "hole": a.hole or int(meta.get("hole", 600)),
            "quality": a.quality or int(meta.get("quality", 50)), "sigma_xy": a.sigma_xy, "sigma_theta": a.sigma_theta,
            "odom": (a.odom or rec_odom) and not a.no_odom, "v_ms": a.v_ms, "w_dps": a.w_dps, "map_moving": a.map_moving, "seed": a.seed,
            "flip": bool(meta.get("flip", False)),
            "followers": not a.no_followers and not meta.get("no_followers") and bool(names_behind(meta.get("name") or meta.get("dog")))}
    secs = rows[-1]["t"] - rows[0]["t"]
    moving = sum(1 for r in rows if (r.get("cmd") or [0, 0]) != [0, 0])
    print(f"{a.file}: {len(rows)}바퀴, {secs:.0f}초, 명령 보낸 바퀴 {moving} · 녹화 설정 max {base['max']} m, hole {base['hole']} mm, "
          f"quality {base['quality']}, 이동량 {'켬' if base['odom'] else '끔'}, B·C 빼기 {'켬' if base['followers'] else '끔'}")
    if a.compare and rec_odom:   # 새 녹화(SLAM 3 m · 이동량): 예전 설정과 비교
        presets = [("녹화 설정 그대로", {}), ("이동량 끔", {"odom": False}), ("예전 (1.5 m · 600 · 이동량 끔)", {"max": 1.5, "hole": 600, "odom": False}),
                   ("SLAM 2 m", {"max": 2.0}), ("SLAM 4 m", {"max": 4.0}), ("벽 두께 600", {"hole": 600})]
    elif a.compare:
        presets = [("녹화 설정 그대로", {}),
                   ("+ 이동량", {"odom": True}),
                   ("+ 이동량 · 범위 ±40 mm ±6°", {"odom": True, "sigma_xy": 40, "sigma_theta": 6}),
                   ("벽 두께 300", {"hole": 300}),
                   ("거리 제한 3 m", {"max": 3.0}),
                   ("+ 이동량 · 벽 300 · 3 m", {"odom": True, "hole": 300, "max": 3.0})]
    else:
        presets = [("이 설정", {})]
    results = []
    for name, over in presets:
        cfg = {**base, **over}
        r = replay(meta, rows, cfg)
        results.append((name, cfg, r))
        print(f"  {name:26s} 서서 튐 {len(r['jumps']):3d}번 · 이동 {r['length_m']:5.1f} m · 벽 칸 {r['walls']:6d} · SLAM {r['updates']}회")
    n = len(results)
    cols = min(3, n)
    fig, axes = plt.subplots((n + cols - 1) // cols, cols, figsize=(5 * cols, 5 * ((n + cols - 1) // cols)), squeeze=False)
    for ax in axes.flat[n:]:
        ax.axis("off")
    for ax, (name, cfg, r) in zip(axes.flat, results):
        draw(ax, r, f"{name}\nmax {cfg['max']} · hole {cfg['hole']} · ±{cfg['sigma_xy']:g} mm ±{cfg['sigma_theta']:g}°"
                    f"{' · 이동량' if cfg['odom'] else ''}\n서서 튐 {len(r['jumps'])}번 (빨간 점) · 이동 {r['length_m']:.1f} m")
    fig.suptitle(f"{Path(a.file).name} · {len(rows)}바퀴 · {secs:.0f}초", fontsize=10)
    out = Path(a.file).with_name(Path(a.file).name.replace(".jsonl.gz", "") + ("_compare.png" if a.compare else "_replay.png"))
    fig.savefig(out, dpi=110, bbox_inches="tight")
    print(f"저장: {out}")


if __name__ == "__main__":
    main()
