"""多种子/双方离线闭环回归（0.5× 分辨率加速）并写入 outputs/multiseed_report.json。

说明：运行环境是协议一致离线验证台 MockRuneSim（非 Gazebo），用于检查控制器
在固定靶/随机固定/小机关/大机关各阶段及不同随机种子下的稳定性。
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "official_sim" / "scripts"))
sys.path.insert(0, str(ROOT / "official_sim" / "ros2_ws" / "src" / "robomini_aim"))

import offline_mock_sim as mock  # noqa: E402

RUNS = [
    ("blue", 1), ("blue", 2), ("blue", 3), ("blue", 4), ("blue", 5), ("red", 7),
]


def main() -> None:
    out = []
    t0 = time.time()
    for team, seed in RUNS:
        r = mock.run(seed=seed, max_seconds=60.0, team=team, scale=0.5)
        res = {
            "team": team,
            "seed": seed,
            "all_done": bool(r["all_done"]),
            "score": int(r["score"]),
            "score_max": int(r["score_max_expected"]),
            "hits": int(r["hits_total"]),
            "shots": int(r["shots_fired"]),
            "invalid_hits": int(r["invalid_hits"]),
            "misses": int(r["misses_total"]),
            "sim_time_s": round(float(r["sim_time_s"]), 3),
            "hit_residual_max_mm": round(float(r["hit_residual_m"]["max"] or 0.0) * 1000.0, 1),
        }
        out.append(res)
        print(f"{team:4s} seed={seed}: all_done={res['all_done']} score={res['score']}/{res['score_max']} "
              f"hits={res['hits']}/{res['shots']} misses={res['misses']} "
              f"time={res['sim_time_s']}s residual_max={res['hit_residual_max_mm']}mm")
    report = {
        "note": "official-protocol mock (NOT Gazebo), scale=0.5 (debug resolution), auto mode",
        "is_real_gazebo": False,
        "runs": out,
    }
    path = ROOT / "outputs" / "multiseed_report.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"写入 {path}，总耗时 {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()

