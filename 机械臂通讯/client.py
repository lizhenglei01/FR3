"""兼容入口，使用项目根目录的 SIRIUS 客户端。"""

from pathlib import Path
import runpy
import sys


if __name__ == "__main__":
    project = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(project))
    runpy.run_path(str(project / "client.py"), run_name="__main__")
