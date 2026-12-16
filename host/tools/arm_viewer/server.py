"""本地 Web 服务：只绑 127.0.0.1，把串口状态推给 3D 预览页。

不依赖云服务，也不对外暴露。浏览器只是一个显示终端，真正的状态来自 COM 口。

用法：
    python -m tools.arm_viewer --port COM10
    python -m tools.arm_viewer --no-serial          # 无设备时演示模式
    python -m tools.arm_viewer --port COM10 --allow-motion   # 允许页面下发运动

默认是**只读**的：不注册 /api/move，页面按钮只生成命令。
只有显式 --allow-motion 才开放一次一条的 pose 下发，且仍只绑 127.0.0.1。
"""
from __future__ import annotations

import argparse
import asyncio
from pathlib import Path

try:  # CI 不装 FastAPI；这里只为了让路由的类型标注可被 FastAPI 解析
    from fastapi import Request, WebSocket
except ImportError:  # pragma: no cover
    Request = WebSocket = object  # type: ignore[assignment,misc]

from .bridge import ArmBridge

STATIC_DIR = Path(__file__).resolve().parent / "static"


async def _ws_state(websocket: WebSocket):
    """模块级处理器：工厂函数里用装饰器注册路由在本项目环境下会静默 403。"""
    from fastapi import WebSocketDisconnect

    await websocket.accept()
    bridge = websocket.app.state.arm_bridge
    try:
        while True:
            data = await asyncio.to_thread(bridge.poll, 0.2)
            await websocket.send_json(data)
            await asyncio.sleep(0.08)          # 约 10Hz，足够看运动又不刷屏
    except WebSocketDisconnect:
        pass


def create_app(serial_port: str | None, baud: int = 115200, allow_motion: bool = False):

    from fastapi import FastAPI
    from fastapi.responses import JSONResponse
    from fastapi.staticfiles import StaticFiles

    app = FastAPI(title="Arm viewer")
    bridge = ArmBridge(serial_port, baud)
    app.state.arm_bridge = bridge
    app.state.allow_motion = bool(allow_motion)
    app.add_api_websocket_route("/ws", _ws_state)

    @app.on_event("startup")
    def _open() -> None:
        if serial_port:
            bridge.open()

    @app.on_event("shutdown")
    def _close() -> None:
        bridge.close()

    @app.get("/api/state")
    async def state_once():
        data = await asyncio.to_thread(bridge.poll, 0.2)
        return JSONResponse(data)

    @app.get("/api/config")
    async def config():
        from .bridge import desk_height, limits_state
        st = limits_state()
        return JSONResponse({
            "allow_motion": bool(allow_motion),
            "h": desk_height(),
            "bounds": st["bounds"],
            "joints": st["joints"],
        })

    @app.get("/api/limits")
    async def get_limits():
        """只读：安全限位固定（按逆运动学可达范围），面板只展示不可改。"""
        from .bridge import limits_state
        return JSONResponse(limits_state())

    if allow_motion:
        @app.post("/api/joint")
        async def joint(request: Request):
            """只改一个关节角（如腕俯仰 wrist），其余三轴保持当前回读值。"""
            try:
                body = await request.json()
                result = await asyncio.to_thread(
                    bridge.move_joint,
                    str(body["name"]), float(body["angle"]), int(body.get("ms", 0)))
                return JSONResponse(result)
            except (KeyError, TypeError, ValueError) as exc:
                return JSONResponse({"error": str(exc)}, status_code=400)


        @app.post("/api/move")
        async def move(request: Request):
            """收桌面系 D 目标，换算与越界检查都在 bridge.move_to 里做。"""
            try:
                body = await request.json()
                result = await asyncio.to_thread(
                    bridge.move_to,
                    float(body["x"]), float(body["y"]), float(body["z"]),
                    float(body["pitch"]), int(body.get("ms", 1500)))
                return JSONResponse(result)
            except (KeyError, TypeError, ValueError) as exc:
                return JSONResponse({"error": str(exc)}, status_code=400)

    app.mount("/", StaticFiles(directory=str(STATIC_DIR), html=True), name="static")
    return app


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="机械臂 3D 调试查看器")
    ap.add_argument("--port", default=None, help="机械臂主控串口，如 COM10；不填则用演示姿态")
    ap.add_argument("--no-serial", action="store_true", help="显式不使用串口（等价不填 --port）")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--host", default="127.0.0.1", help="只绑本机，别改成 0.0.0.0")
    ap.add_argument("--web-port", type=int, default=8765)
    ap.add_argument("--no-open", action="store_true", help="不自动打开浏览器")
    ap.add_argument("--allow-motion", action="store_true",
                    help="显式开放页面下发 pose（默认只读，只生成命令）")
    a = ap.parse_args(argv)
    if a.no_serial:
        a.port = None

    try:
        import uvicorn
    except ImportError as exc:
        raise SystemExit("需要 fastapi 和 uvicorn：pip install fastapi uvicorn") from exc

    if a.host not in ("127.0.0.1", "localhost", "::1"):
        raise SystemExit("为了安全，查看器只允许绑定本机地址")

    if a.allow_motion:
        print("[arm_viewer] --allow-motion 已启用：页面按钮会真的下发 pose 让机械臂运动",
              flush=True)
    app = create_app(a.port, a.baud, allow_motion=a.allow_motion)
    if not a.no_open:
        import webbrowser
        webbrowser.open(f"http://127.0.0.1:{a.web_port}/")
    uvicorn.run(app, host=a.host, port=a.web_port, log_level="warning")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
