"""Open the joint USB test panel in the default browser."""

import argparse
import json
import secrets
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import URLError
from urllib.request import urlopen

from .joint import ARM_LABELS, LAMP_LABELS, JointPanel


ASSETS = Path(__file__).with_name("ui")
FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/panel.css": ("panel.css", "text/css; charset=utf-8"),
    "/panel.js": ("panel.js", "application/javascript; charset=utf-8"),
}
PANEL_ID = b"s03-joint-panel"


def action(panel, message):
    operation = message.get("action")
    value = message.get("value")
    if operation == "move" and isinstance(value, str) and value in ARM_LABELS:
        return panel.execute("按钮", ARM_LABELS[value], device="arm", args=value)
    if operation == "scene" and isinstance(value, str) and value in LAMP_LABELS:
        return panel.execute("按钮", LAMP_LABELS[value], device="lamp", args={"mode": value})
    if operation == "brightness" and type(value) is int and 0 <= value <= 100:
        return panel.execute("按钮", f"亮度 {value}%", device="lamp", args={"brightness": value})
    if operation == "voice" and type(value) is bool:
        panel.switch_voice(value)
        return {"ok": True}
    if operation == "scan":
        return panel.scan()
    if operation == "quit":
        panel.exit.set()
        return {"ok": True}
    raise ValueError("无效的面板指令")


def handler_for(panel, token, address):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send_content(self, status, body, content_type="application/json; charset=utf-8"):
            if isinstance(body, dict):
                body = json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'; form-action 'none'")
            self.end_headers()
            self.wfile.write(body)

        def authorized(self):
            return (self.headers.get("Host") == address
                    and secrets.compare_digest(self.headers.get("X-S03-Token", "").encode(), token.encode()))

        def do_GET(self):
            if self.headers.get("Host") != address:
                self.send_content(403, {"error": "请从本机打开控制面板"})
            elif self.path == "/identity":
                self.send_content(200, PANEL_ID, "text/plain")
            elif self.path == "/api/state" and self.authorized():
                self.send_content(200, panel.status())
            elif self.path in FILES:
                filename, kind = FILES[self.path]
                body = (ASSETS / filename).read_bytes()
                if self.path == "/":
                    body = body.replace(b"__SESSION_TOKEN__", token.encode())
                self.send_content(200, body, kind)
            else:
                self.send_content(404, {"error": "页面不存在"})

        def do_POST(self):
            if (self.path != "/api/action" or not self.authorized()
                    or self.headers.get("Origin") != f"http://{address}"):
                self.send_content(403, {"error": "请通过本机控制面板操作"})
                return
            try:
                if self.headers.get_content_type() != "application/json":
                    raise ValueError("无效的面板请求")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1024:
                    raise ValueError("请求内容超出范围")
                self.connection.settimeout(2)
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict):
                    raise ValueError("无效的面板请求")
                self.send_content(200, action(panel, body))
            except (ValueError, RuntimeError, OSError) as exc:
                self.send_content(400, {"error": str(exc)})

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--lamp-port", default="COM7")
    parser.add_argument("--arm-port", default="COM8")
    parser.add_argument("--mic", type=int)
    parser.add_argument("--no-browser", action="store_true")
    options = parser.parse_args()
    address = f"127.0.0.1:{options.port}"
    url = f"http://{address}/"
    panel = JointPanel(options.lamp_port, options.arm_port, options.mic)
    try:
        server = ThreadingHTTPServer(("127.0.0.1", options.port),
                                     handler_for(panel, secrets.token_urlsafe(24), address))
    except OSError:
        try:
            with urlopen(url + "identity", timeout=1) as response:
                already_open = response.read(len(PANEL_ID) + 1) == PANEL_ID
        except (URLError, OSError):
            already_open = False
        if not already_open:
            print(f"控制面板无法启动，本机端口 {options.port} 已被占用。")
            return 1
        if not options.no_browser:
            webbrowser.open(url)
        return 0
    print(f"联合控制面板 {url}", flush=True)
    threading.Thread(target=panel.scan, daemon=True, name="s03-usb-check").start()
    if not options.no_browser:
        threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
    try:
        with server:
            server.timeout = 0.4
            while not panel.exit.is_set() and time.monotonic() - panel.last_seen < 60:
                server.handle_request()
                panel.stop_unattended_voice()
    except KeyboardInterrupt:
        pass
    finally:
        panel.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
