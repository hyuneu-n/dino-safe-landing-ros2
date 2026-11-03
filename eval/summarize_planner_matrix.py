#!/usr/bin/env python3
"""Aggregate repeated H1/H2/H3 Gazebo runs into presentation-ready evidence."""
import argparse
import json
from pathlib import Path
import statistics


def median(rows, key):
    values = [float(r[key]) for r in rows if r.get(key) is not None]
    return statistics.median(values) if values else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", type=Path)
    args = ap.parse_args()
    runs = []
    for path in sorted(args.root.glob("h*_y*/summary.json")):
        row = json.loads(path.read_text())
        row["run"] = path.parent.name
        runs.append(row)
    if not runs:
        raise SystemExit("no matrix summaries found")

    grouped = {}
    for h in (1, 2, 3):
        subset = [r for r in runs if r.get("horizon") == h]
        safe_successes = sum(
            bool(r.get("near_goal_10m")) and
            bool(r.get("trajectory_audit", {}).get("collision_free"))
            for r in subset)
        grouped[str(h)] = {
            "trials": len(subset),
            "goal_reached_trials": sum(bool(r.get("near_goal_10m")) for r in subset),
            "safe_successes": safe_successes,
            "safe_success_rate": safe_successes / len(subset) if subset else None,
            "goal_distance_m_median": median(subset, "goal_distance_m"),
            "plan_ms_median_of_runs": median(subset, "plan_ms_median"),
            "recovery_yaw_median": median(subset, "recovery_yaw_count"),
            "trajectory_clearance_m_min": min(
                (r["trajectory_audit"]["minimum_surface_clearance_m"] for r in subset
                 if r.get("trajectory_audit", {}).get("minimum_surface_clearance_m") is not None),
                default=None),
            "collision_free_trials": sum(
                bool(r.get("trajectory_audit", {}).get("collision_free")) for r in subset),
        }

    result = {"scope": "same world, start y = -3/0/+3 m",
              "runs": runs, "by_horizon": grouped}
    (args.root / "matrix_summary.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    lines = [
        "# Horizon 반복 실험",
        "",
        "동일한 차단 회랑에서 시작 y를 -3m, 0m, +3m로 바꿔 각 horizon을 반복 실행했다.",
        "목표 10m 이내 도달과 기체 외곽 무관통을 모두 만족해야 성공으로 판정한다.",
        "",
        "| Horizon | 안전 성공 | 목표 도달 | 목표거리 중앙값 | 계획시간 중앙값 | 재관측 중앙값 | 최소 표면 여유 | 무관통 실행 |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for h in (1, 2, 3):
        s = grouped[str(h)]
        f = lambda v: "-" if v is None else f"{v:.2f}"
        lines.append(
            f"| {h} | {s['safe_successes']}/{s['trials']} | {s['goal_reached_trials']}/{s['trials']} | "
            f"{f(s['goal_distance_m_median'])}m | "
            f"{f(s['plan_ms_median_of_runs'])}ms | {f(s['recovery_yaw_median'])}회 | "
            f"{f(s['trajectory_clearance_m_min'])}m | {s['collision_free_trials']}/{s['trials']} |")
    lines.extend(["", "이 표는 세 초기 위치에 대한 반복성만 측정한다. 다른 장애물 배치에 대한 일반화 성능은 별도 실험이 필요하다.", ""])
    text = "\n".join(lines)
    (args.root / "matrix_summary.md").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
