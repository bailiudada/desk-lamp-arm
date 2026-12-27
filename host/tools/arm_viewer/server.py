"""统一面板的 3D 调试子应用，连接及生命周期均由主面板管理。"""
from __future__ import annotations

import asyncio
from pathlib import Path

try:  # CI 不装 FastAPI；这里只为了让路由的类型标注可被 FastAPI 解析
    from fastapi import Request, WebSocket
except ImportError:  # pragma: no cover
    Request = WebSocket = object  # type: ignore[assignment,misc]

from .bridge import PreviewBridge, SharedBridge, desk_height, limits_state, pose_bounds
from lamp_host.aim import plan_pose
from .presets import PresetPlayer, list_presets, save_preset, validate_preset

STATIC_DIR = Path(__file__).resolve().parent / "static"


async def _ws_state(websocket: WebSocket):
    """模块级处理器：工厂函数里用装饰器注册路由在本项目环境下会静默 403。"""
    from fastapi import WebSocketDisconnect

    panel = websocket.app.state.panel
    if (websocket.client.host not in ("127.0.0.1", "::1", "testclient")
            or not panel._host_ok(websocket.headers.get("host", ""))
            or not panel._authorized(websocket.query_params.get("token", ""))):
        await websocket.close(code=1008)
        return
    await websocket.accept()
    bridge = websocket.app.state.arm_bridge
    try:
        while True:
            data = await asyncio.to_thread(bridge.poll, 0.2)
            await websocket.send_json(data)
            await asyncio.sleep(0.08)          # 约 10Hz，足够看运动又不刷屏
    except WebSocketDisconnect:
        pass


def create_app(panel, *, allow_motion: bool = False):
    from fastapi import FastAPI
    from fastapi.responses import HTMLResponse, JSONResponse
    from fastapi.staticfiles import StaticFiles

    app = FastAPI(title="Arm viewer")
    app.state.panel = panel
    bridge = SharedBridge(panel) if allow_motion else PreviewBridge()

    @app.get("/")
    def embedded(request: Request):
        html = (STATIC_DIR / "index.html").read_text(encoding="utf8")
        meta = f'<meta name="panel-token" content="{panel.token}">'
        html = html.replace("<head>", "<head>" + meta)
        html = html.replace("<script ", f'<script nonce="{request.state.nonce}" ')
        return HTMLResponse(html, headers={"Cache-Control": "no-store"})

    player = PresetPlayer(bridge)
    bridge.on_disconnect = player.disconnected
    app.state.arm_bridge = bridge
    app.state.allow_motion = bool(allow_motion)
    app.state.preset_player = player
    app.add_api_websocket_route("/ws", _ws_state)

    @app.exception_handler(OSError)
    async def connection_error(request: Request, exc: OSError):
        return JSONResponse({"error": "设备通信中断，请等待重连并核对实测位置"}, status_code=503)

    @app.exception_handler(RuntimeError)
    async def busy(request: Request, exc: RuntimeError):
        return JSONResponse({"error": str(exc), "sent": False}, status_code=409)

    @app.get("/api/state")
    async def state_once():
        data = await asyncio.to_thread(bridge.poll, 0.2)
        return JSONResponse(data)

    @app.get("/api/config")
    async def config():
        st = limits_state()
        return JSONResponse({
            "allow_motion": bool(allow_motion),
            "h": desk_height(),
            "bounds": st["bounds"],
            "joints": st["joints"],
            "transport": "shared" if allow_motion else "demo",
        })

    @app.get("/api/limits")
    async def get_limits():
        """只读：安全限位固定（按逆运动学可达范围），面板只展示不可改。"""
        return JSONResponse(limits_state())

    # ---------------- 预设动作库（读写文件，不触碰串口） ----------------
    @app.get("/api/presets")
    async def get_presets():
        return JSONResponse({"presets": list_presets()})

    @app.post("/api/presets")
    async def post_preset(request: Request):
        """保存/导入一个预设到 host/presets/<name>.json（同名覆盖）。"""
        try:
            body = await request.json()
            projected = await asyncio.to_thread(validate_preset, body, adjust=True)
            preset = await asyncio.to_thread(save_preset, projected)
            if panel.show.remote:
                from lamp_host.brain.agent import library
                remote = panel.show.remote
                remote.catalog = await asyncio.to_thread(library)
            return JSONResponse({"ok": True, "preset": preset})
        except (ValueError, TypeError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)

    @app.get("/api/presets/status")
    async def preset_status():
        return JSONResponse(player.state)

    @app.get("/api/head")
    async def head_state():
        try:
            return JSONResponse(await asyncio.to_thread(bridge.head_state))
        except (RuntimeError, OSError, ValueError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=503)

    if allow_motion:
        @app.post("/api/focus")
        async def focus(request: Request):
            try:
                if player.playing:
                    raise RuntimeError("请先停止预设播放")
                body = await request.json()
                result = await asyncio.to_thread(bridge.set_focus, body["target"])
                return JSONResponse(result)
            except (RuntimeError, OSError, KeyError, TypeError, ValueError) as exc:
                return JSONResponse({"error": str(exc)}, status_code=400)

        @app.post("/api/joint")
        async def joint(request: Request):
            """只改一个关节角（如腕俯仰 wrist），其余三轴保持当前回读值。"""
            try:
                if player.playing:
                    return JSONResponse({"error": "请先停止预设播放"}, status_code=409)
                body = await request.json()
                result = await asyncio.to_thread(
                    bridge.move_joint,
                    str(body["name"]), float(body["angle"]), int(body.get("ms", 0)))
                return JSONResponse(result, status_code=200 if result.get("sent") else 409)
            except (KeyError, TypeError, ValueError) as exc:
                return JSONResponse({"error": str(exc)}, status_code=400)

        @app.post("/api/move")
        async def move(request: Request):
            """收桌面系 D 目标，换算与越界检查都在 bridge.move_to 里做。"""
            try:
                body = await request.json()
                requested = tuple(float(body[k]) for k in ("x", "y", "z", "pitch"))
                aim = await asyncio.to_thread(plan_pose, *requested, height=desk_height(),
                                              bounds=pose_bounds(), illuminate=False)
                result = await asyncio.to_thread(bridge.move_to, *aim.pose, int(body.get("ms", 1500)))
                result.update(adjusted=requested != aim.pose, pose=aim.pose)
                if not result["sent"] or "OK pose" not in result["reply"]:
                    return JSONResponse(result, status_code=409)
                return JSONResponse(result)
            except (KeyError, TypeError, ValueError) as exc:
                return JSONResponse({"error": str(exc)}, status_code=400)

        @app.post("/api/presets/play")
        async def play_preset(request: Request):
            """真机播放当前编辑的预设（不必先保存）。"""
            try:
                body = await request.json()
                preset = await asyncio.to_thread(player.play, body)
                return JSONResponse({"ok": True, "name": preset["name"],
                                     "total": len(preset["steps"]), "steps": preset["steps"]})
            except (ValueError, TypeError, RuntimeError) as exc:
                return JSONResponse({"error": str(exc)}, status_code=400)

        @app.post("/api/presets/stop")
        async def stop_preset():
            state = await asyncio.to_thread(player.stop)
            return JSONResponse({"ok": True, "state": state})

    app.mount("/", StaticFiles(directory=str(STATIC_DIR), html=True), name="static")
    return app
