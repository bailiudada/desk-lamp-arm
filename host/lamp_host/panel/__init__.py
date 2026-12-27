"""S04 · 上位机 Web 调试面板。

模块划分：

* ``hub.py``    事件环 + 视觉叠加缓存（不依赖 FastAPI，可单测）；
* ``state.py``  后台轮询设备 ``status`` / ``get``，解析成 JSON 快照；
* ``draw.py``   检测框 / 17 点骨架 / HUD 的绘制与 JPEG 编码；
* ``video.py``  视频编码线程（共享 ``rt.video``，限速、只推最新帧）；
* ``app.py``    FastAPI 路由、WebSocket、MJPEG、控制接口；
* ``show.py`` 和 ``performances.py`` 管理手机遥控及演示编排。
"""
from .hub import PANEL_VERSION

__all__ = ["PANEL_VERSION"]
