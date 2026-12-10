"""apps/studio/launch_studio.py — 上位机业务线目录内直达启动入口。"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from launch_studio import main

if __name__ == "__main__":
    sys.exit(main())
