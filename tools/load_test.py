"""Pi 부하 시험: 허브(Docker) + SLAM + 사람·행동 인식을 함께 돌리며 전원·온도·속도를 자동으로 기록한다.

시연 때 Pi 가 맡는 일(lidar_slam.py + pose_detect.py)을 이 스크립트가 직접 켜고, 정해진 시간 동안
1초마다 vcgencmd get_throttled · measure_temp, /proc/loadavg, (가능하면) X1200 배터리를 읽고,
두 프로그램의 출력에서 추론 회/초와 SLAM 갱신 횟수를 뽑는다. 끝나면 둘을 Ctrl+C 처럼 멈추고(지도 저장),
결과를 logs/load_test/<시각>.json · .txt 에 저장하고 대시보드 타임라인에 요약 이벤트를 보낸다.

Pi 에서 (허브는 Docker 로 켜져 있고, C1 은 USB, 카메라 A 는 허브에 연결된 상태):
    cd ~/mechdog-patrol-monitor && source .venv/bin/activate
    python tools/load_test.py                       # 3분 (앞 20초는 모델 준비라 통계에서 뺌)
    python tools/load_test.py --seconds 600         # 10분
    python tools/load_test.py --no-slam             # 인식만 / --no-pose: SLAM 만

판정 기준 (측정 기록표 D-15 19번 줄): throttled 가 내내 0x0, 온도 80 °C 미만, 5분 평균 load 4 미만, 추론 3 회/초 이상.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import signal
import socket
import statistics
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POSE_RE = re.compile(r"\[([\d.]+) 회/초 추론")
SLAM_RE = re.compile(r"SLAM (\d+)회")
# X1200 배터리 칩(MAX17040, I2C 0x36): 시스템 Python 의 smbus2 로 읽는다 (venv 에는 없을 수 있음)
BATTERY_PY = ("import smbus2;b=smbus2.SMBus(1);v=b.read_i2c_block_data(0x36,2,2);s=b.read_i2c_block_data(0x36,4,2);"
              "print(((v[0]<<8|v[1])>>4)*1.25/1000, s[0]+s[1]/256)")


def run_quiet(cmd: list[str], timeout: float = 3.0) -> str | None:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None


def read_throttled() -> int | None:
    out = run_quiet(["vcgencmd", "get_throttled"])           # throttled=0x0
    return int(out.split("=")[1], 16) if out and "=" in out else None


def read_temp() -> float | None:
    out = run_quiet(["vcgencmd", "measure_temp"])            # temp=49.4'C
    m = re.search(r"([\d.]+)", out or "")
    return float(m.group(1)) if m else None


def read_load() -> list[float] | None:
    try:
        return [round(float(x), 2) for x in Path("/proc/loadavg").read_text().split()[:3]]
    except OSError:
        return [round(x, 2) for x in os.getloadavg()] if hasattr(os, "getloadavg") else None


def read_battery() -> tuple[float, float] | None:
    out = run_quiet(["/usr/bin/python3", "-c", BATTERY_PY])
    try:
        v, pct = (float(x) for x in out.split())
        return (round(v, 3), round(pct, 1)) if v > 0 else None
    except (AttributeError, ValueError):
        return None


class Child:
    """자식 프로그램 하나: 출력을 읽어 숫자를 뽑고, 마지막 줄들을 기억한다."""

    def __init__(self, name: str, argv: list[str], pattern: re.Pattern, t0: float):
        self.name, self.pattern, self.t0 = name, pattern, t0
        self.values: list[tuple[float, float]] = []
        self.tail: list[str] = []
        self.proc = subprocess.Popen(argv, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     env={**os.environ, "PYTHONUNBUFFERED": "1"})
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        buf = b""
        while chunk := self.proc.stdout.read1(4096):
            buf += chunk
            *lines, buf = re.split(rb"[\r\n]", buf)        # lidar_slam 은 \r 로 같은 줄을 고쳐 씀
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                self.tail = (self.tail + [line])[-30:]
                if m := self.pattern.search(line):
                    self.values.append((round(time.time() - self.t0, 2), float(m.group(1))))

    def stop(self, wait: float = 12.0) -> None:
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)              # Ctrl+C 와 같게: lidar_slam 은 지도 저장
            try:
                self.proc.wait(wait)
            except subprocess.TimeoutExpired:
                self.proc.terminate()


def summarize(a, samples, pose, slam, t_end) -> dict:
    after = lambda xs: [x for x in xs if x[0] >= a.warmup]
    s = [x for x in samples if x["t"] >= a.warmup] or samples
    out: dict = {"seconds": round(t_end, 1), "warmup": a.warmup}
    if pose is not None:
        rates = [v for _, v in after(pose.values)]
        out["pose_rate"] = ({"min": min(rates), "median": round(statistics.median(rates), 1), "max": max(rates), "n": len(rates)}
                            if rates else None)
    if slam is not None:
        pts = after(slam.values)
        out["slam_hz"] = round((pts[-1][1] - pts[0][1]) / (pts[-1][0] - pts[0][0]), 1) if len(pts) >= 2 and pts[-1][0] > pts[0][0] else None
    thr = [x["throttled"] for x in s if x["throttled"] is not None]
    any_bits = 0
    for t in thr:
        any_bits |= t                                                # 한 번이라도 켜진 비트
    out["throttled_any"] = hex(any_bits) if thr else None
    out["throttled_ok"] = (all(t == 0 for t in thr)) if thr else None
    temps = [x["temp"] for x in s if x["temp"] is not None]
    out["temp_max"] = max(temps) if temps else None
    loads = [x["load"] for x in s if x["load"]]
    out["load1_max"] = max(l[0] for l in loads) if loads else None
    out["load5_end"] = loads[-1][1] if loads else None
    bats = [(x["t"], x["battery"]) for x in samples if x.get("battery")]
    if len(bats) >= 2:
        (t1, (v1, p1)), (t2, (v2, p2)) = bats[0], bats[-1]
        out["battery"] = {"start_v": v1, "start_pct": p1, "end_v": v2, "end_pct": p2,
                          "pct_per_h": round((p1 - p2) / ((t2 - t1) / 3600), 1) if t2 - t1 >= 60 else None}   # 1분 미만은 의미 없음
    checks = {
        "throttled 0x0": out["throttled_ok"],
        "온도 < 80 °C": None if out["temp_max"] is None else out["temp_max"] < 80,
        "5분 load < 4": None if out["load5_end"] is None else out["load5_end"] < 4,
    }
    if "pose_rate" in out:
        checks["추론 ≥ 3 회/초"] = None if not out["pose_rate"] else out["pose_rate"]["median"] >= 3
    out["checks"] = checks
    # 측정이 제대로 안 됐으면 통과·미달을 판정하지 않는다 (켠 프로그램의 숫자가 없거나, 중간에 멈췄거나, 너무 짧음)
    invalid = []
    if pose is not None and not out.get("pose_rate"):
        invalid.append("추론 값 없음")
    if slam is not None and not out.get("slam_hz"):
        invalid.append("SLAM 값 없음")
    if t_end < a.warmup + 30:
        invalid.append(f"너무 짧음 ({t_end:.0f}초, 최소 {a.warmup + 30:.0f}초)")
    out["invalid"] = invalid
    out["pass"] = None if invalid else all(v for v in checks.values() if v is not None)
    return out


def summary_text(r: dict, label: str) -> str:
    parts = [f"🧪 Pi 부하 시험 ({label}) {r['seconds']:.0f}초"]
    if r.get("pose_rate"):
        p = r["pose_rate"]; parts.append(f"추론 {p['min']}~{p['max']} 회/초 (중간 {p['median']})")
    elif "pose_rate" in r:
        parts.append("추론 값 없음")
    if "slam_hz" in r:
        parts.append(f"SLAM {r['slam_hz']} Hz" if r["slam_hz"] else "SLAM 값 없음")
    parts.append(f"throttled {r['throttled_any']}")
    if r["temp_max"] is not None: parts.append(f"최고 {r['temp_max']:.1f} °C")
    if r["load5_end"] is not None: parts.append(f"load(5분) {r['load5_end']:.2f}")
    if r.get("battery"):
        b = r["battery"]; parts.append(f"배터리 {b['start_pct']:.0f}→{b['end_pct']:.0f}%" + (f" ({b['pct_per_h']} %/h)" if b["pct_per_h"] is not None else ""))
    if r["invalid"]:
        parts.append("→ 측정 안 됨: " + ", ".join(r["invalid"]))
    else:
        parts.append("→ 통과" if r["pass"] else "→ 기준 미달: " + ", ".join(k for k, v in r["checks"].items() if v is False))
    return " · ".join(parts)


def main() -> None:
    ap = argparse.ArgumentParser(description="Pi 부하 시험 (허브 + SLAM + 사람·행동 인식) 자동 기록")
    ap.add_argument("--seconds", type=float, default=180, help="잴 시간 (초)")
    ap.add_argument("--warmup", type=float, default=20, help="앞의 이 시간은 통계에서 뺌 (모델 준비)")
    ap.add_argument("--hub", default="127.0.0.1")
    ap.add_argument("--name", default="A", help="카메라·로봇견 이름")
    ap.add_argument("--camera", help="기본: http://<hub>:8000/api/camera/<name>/stream")
    ap.add_argument("--model", default="yolo11n-pose_ncnn_model")
    ap.add_argument("--no-slam", action="store_true")
    ap.add_argument("--no-pose", action="store_true")
    ap.add_argument("--no-battery", action="store_true")
    ap.add_argument("--slam-cmd", help=argparse.SUPPRESS)   # 시험용: SLAM 대신 돌릴 명령
    ap.add_argument("--pose-cmd", help=argparse.SUPPRESS)
    ap.add_argument("--out", default=str(ROOT / "logs" / "load_test"))
    a = ap.parse_args()
    camera = a.camera or f"http://{a.hub}:8000/api/camera/{a.name}/stream"
    py = [sys.executable, "-u"]
    label = " + ".join(x for x, off in (("허브", False), ("SLAM", a.no_slam), ("pose_detect", a.no_pose)) if not off)

    t0 = time.time()
    slam = None if a.no_slam else Child("slam", shlex.split(a.slam_cmd) if a.slam_cmd else
                                        py + ["brain/lidar_slam.py", "--hub", a.hub, "--no-window"], SLAM_RE, t0)
    pose = None if a.no_pose else Child("pose", shlex.split(a.pose_cmd) if a.pose_cmd else
                                        py + ["brain/pose_detect.py", "--model", a.model, "--camera", camera,
                                              "--monitor", a.hub, "--name", a.name], POSE_RE, t0)
    print(f"부하 시험 시작: {label}, {a.seconds:.0f}초 (앞 {a.warmup:.0f}초 제외). Ctrl+C 로 일찍 끝내도 저장됨", flush=True)
    samples: list[dict] = []
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    try:
        while not stop.is_set() and time.time() - t0 < a.seconds:
            t = round(time.time() - t0, 1)
            row = {"t": t, "throttled": read_throttled(), "temp": read_temp(), "load": read_load()}
            if not a.no_battery and int(t) % 10 == 0:
                row["battery"] = read_battery()
            samples.append(row)
            dead = [c.name for c in (slam, pose) if c and c.proc.poll() is not None]
            if dead:
                print(f"\n멈춘 프로그램: {', '.join(dead)} → 시험 끝냄 (아래 마지막 출력 확인)", flush=True)
                break
            last_p = pose.values[-1][1] if pose and pose.values else "-"
            last_s = int(slam.values[-1][1]) if slam and slam.values else "-"
            print(f"\r{t:5.0f}s · 추론 {last_p} 회/초 · SLAM {last_s}회 · throttled {hex(row['throttled']) if row['throttled'] is not None else '-'}"
                  f" · {row['temp'] or '-'} °C · load {row['load'][0] if row['load'] else '-'}   ", end="", flush=True)
            stop.wait(1.0)
    finally:
        if not a.no_battery:
            samples.append({"t": round(time.time() - t0, 1), "throttled": read_throttled(), "temp": read_temp(),
                            "load": read_load(), "battery": read_battery()})
        t_end = time.time() - t0
        for c in (slam, pose):
            if c: c.stop()
    r = summarize(a, samples, pose, slam, t_end)
    text = summary_text(r, label)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    stem = out / datetime.now().strftime("%Y%m%d_%H%M%S")
    stem.with_suffix(".json").write_text(json.dumps({"label": label, "summary": r, "samples": samples,
        "slam": slam.values if slam else None, "pose": pose.values if pose else None,
        "slam_tail": slam.tail if slam else None, "pose_tail": pose.tail if pose else None}, ensure_ascii=False, indent=1))
    stem.with_suffix(".txt").write_text(text + "\n\n" + json.dumps(r, ensure_ascii=False, indent=1) + "\n")
    try:   # 대시보드 타임라인에도 (허브가 꺼져 있으면 무시)
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(json.dumps(
            {"type": "event", "from": "pi", "level": "info" if r["pass"] else "warn", "text": text}).encode(), (a.hub, 9000))
    except OSError:
        pass
    print("\n\n" + text)
    print(f"저장: {stem}.txt / .json")
    for c in (slam, pose):
        if c and not c.values:
            print(f"\n[{c.name}] 숫자를 못 읽음. 마지막 출력:\n  " + "\n  ".join(c.tail[-8:]))


if __name__ == "__main__":
    main()
