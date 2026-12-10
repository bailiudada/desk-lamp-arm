"""在 VS Code 里直接右键运行视觉 demo（等价于 ``cd host && python -m lamp_host.vision.demo``）。

单独跑 ``lamp_host/vision/demo.py`` 会因为父包不在 ``sys.path`` 里而 import 失败，
这个 launcher 负责把 ``host/`` 放进路径、并把工作目录切过去（权重、settings.yaml、
runs/ 都是相对 host/ 找的）。

命令行方式仍然可用，两者等价：

    python -m lamp_host.vision.demo
    python vision_demo.py --camera 1
"""
if __name__ == "__main__":
    import os
    import sys
    from pathlib import Path

    HOST = Path(__file__).resolve().parent
    sys.path.insert(0, str(HOST))
    os.chdir(HOST)

    from lamp_host.vision.demo import main

    raise SystemExit(main())
