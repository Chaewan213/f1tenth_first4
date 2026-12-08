#!/usr/bin/env python3
"""devkit 실행: 파라미터 튜닝 + 출발 전 점검 + 주행 기록 웹 도구.

  python3 start_site.py --mock            # 노트북에서 ROS 없이 화면 시험
  bash run_site.sh                         # Jetson (ROS 2 와 우리 워크스페이스를 source 한 뒤)
"""

import argparse
import json
from pathlib import Path

from core import Hub
from server import run_server

ROOT = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser(description="F1TENTH devkit")
    ap.add_argument("--config", default=str(ROOT / "config.json"))
    ap.add_argument("--port", type=int)
    ap.add_argument("--runs-dir")
    ap.add_argument("--mock", action="store_true", help="ROS 없이 가짜 데이터로 실행")
    a = ap.parse_args()
    cfg = json.loads(Path(a.config).read_text(encoding="utf-8"))
    if a.port:
        cfg["port"] = a.port
    if a.runs_dir:
        cfg["runs_dir"] = a.runs_dir

    if a.mock:
        from mock_adapter import MockAdapter
        adapter = MockAdapter(cfg)
    else:
        try:
            from ros_adapter import RosAdapter
            adapter = RosAdapter(cfg)
        except ImportError as e:
            print(f"[WARN] rclpy 를 불러올 수 없어 mock 으로 실행합니다 ({e}). ROS 2 를 source 했는지 확인하세요.")
            from mock_adapter import MockAdapter
            adapter = MockAdapter(cfg)
    hub = Hub(adapter, cfg, ROOT)
    run_server(hub, cfg.get("host", "0.0.0.0"), int(cfg.get("port", 8770)))


if __name__ == "__main__":
    main()
