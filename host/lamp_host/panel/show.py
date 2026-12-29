"""手机演示遥控。独立的局域网白名单接口，复用本机 Runtime。"""
import base64
from collections import deque
import ipaddress
from pathlib import Path
import secrets
import socket
import threading
import time

import uvicorn
from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import HTMLResponse, PlainTextResponse

from ..brain.agent import LABELS, library, Nudge
from ..brain.brain import Plan, ToolCall
from ..link.focus import FOCUS_COMMANDS, FOCUS_LEVELS
from ..link.light import valid_light
from ..voice.speaker import WindowsSpeaker
from . import performances

STATIC = Path(__file__).with_name("static")
SCENES = {
    **performances.SHOWS,
    "phone": ("玩手机提醒", "shake", "又在偷偷玩手机啦？先把手机放下，专心把手头的作业做完吧。"),
    "strict": ("严肃督促", "sigh", "说好只看一分钟，都过去多久了？手机放一边，现在开始学习。"),
    "posture": ("坐姿纠正", "alert", "背又弯下去啦。坐直一点，肩膀放松，眼睛离桌面远一点。"),
    "rest": ("休息一下", "nod", "已经专注很久啦，放松一下眼睛，看看远处吧。"),
    "praise": ("完成鼓励", "nod", "今天的任务完成啦，表现真棒！休息一下，给自己点个赞吧。"),
}
ACTIONS = {k: v for k,v in LABELS.items() if k != "breathe"}
ACTIONS["sajiao"] = "撒娇"
NETWORKS = tuple(map(ipaddress.ip_network, ("10.0.0.0/8","172.16.0.0/12","192.168.0.0/16")))


def interfaces(device):
    import psutil
    try:
        dest = ipaddress.ip_address(device)
    except ValueError:
        dest = None
    found = []
    for name, addrs in psutil.net_if_addrs().items():
        for addr in addrs:
            if addr.family != socket.AF_INET or not addr.netmask:
                continue
            ip = ipaddress.ip_interface(f"{addr.address}/{addr.netmask}")
            if not any(ip.ip in net for net in NETWORKS):
                continue
            found.append(dict(name=name, ip=addr.address, network=str(ip.network),
                              matches=bool(dest and dest in ip.network)))
    return sorted(found, key=lambda x: (not x["matches"], not any(
        n in x["name"].lower() for n in ("wlan","wi-fi","无线"))))


def pairing_pin():
    return f"{secrets.randbelow(10_000):04d}"


def qr(uri):
    import cv2
    raw = cv2.QRCodeEncoder_create().encode(uri)
    img = cv2.copyMakeBorder(raw,4,4,4,4,cv2.BORDER_CONSTANT,value=255)
    img = cv2.resize(img,None,fx=9,fy=9,interpolation=cv2.INTER_NEAREST)
    return img


class Remote:
    def __init__(self, panel, address, port):
        self.panel = panel
        self.rt = panel.rt
        self.address = address
        self.network = ipaddress.ip_network(address["network"])
        self.host = f"{address['ip']}:{port}"
        self.url = f"http://{self.host}/"
        self.pin = pairing_pin()
        self.token = secrets.token_urlsafe(24)
        self.attempts = deque()
        self.active = True
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.busy = False
        self.result = {"message":"可以开始展示", "ok":True}
        self.catalog = library()
        self.last_client = 0
        self.app = self.build()

    def log(self, msg, ok=True):
        self.result = dict(message=msg,ok=ok)
        self.panel.hub.log("SHOW",msg,level="info" if ok else "warn")

    def state(self):
        snap = self.panel.cache.snapshot()
        st = snap.get("status") or {}
        return dict(online=bool(snap.get("online")), arm=st.get("arm"), mode=st.get("mode"),
                    action=st.get("action"), moving=bool(st.get("busy") or st.get("arm")=="MOVING"),
                    light=st.get("light") or {}, pose=snap.get("pose") or {}, focus_levels=FOCUS_LEVELS,
                    busy=self.busy, result=self.result, tracking=self.rt.tracking.snapshot(),
                    reminders=self.rt.senses.enabled, perception=hasattr(self.rt.brain,"decide"),
                    continuous=self.panel._voice_state()["running"],
                    scenes={k:dict(title=v[0],text=v[2],action=v[1] if k in performances.SHOWS else ACTIONS[v[1]]) for k,v in SCENES.items()},
                    actions=ACTIONS, presets={k:p["label"] for k,p in self.catalog.items()})

    def stop(self):
        with self.lock:
            self.cancel.set()
        self.rt.tracking.stop()
        try:
            link = self.rt.link
            link.stop()
            ok = bool(link.last_ok)
        except Exception:
            ok = False
        self.log("已急停，跟踪已取消" if ok else "急停未确认，请检查设备", ok)
        return dict(ok=ok, message=self.result["message"])

    def submit(self, cmd, arg):
        if cmd == "stop":
            return self.stop()
        if cmd == "unfollow":
            self.rt.tracking.stop()
            return dict(ok=True,message="已取消跟踪")
        if cmd == "reminders" and type(arg) is bool and hasattr(self.rt.brain,"decide"):
            self.rt.senses.enabled = arg
            self.rt.senses.paused_until = 0
            return dict(ok=True,message="自动提醒已开启" if arg else "自动提醒已暂停")
        calls = []
        scene = None
        if cmd == "scene" and isinstance(arg,str) and arg in SCENES:
            scene = SCENES[arg]
            label = scene[0]
            if arg not in performances.SHOWS:
                calls = [ToolCall("arm.action",{"name":scene[1]})]
        elif cmd == "action" and isinstance(arg,str) and arg in ACTIONS:
            label = ACTIONS[arg]
            keys = ["shake","nod"] if arg == "sajiao" else [arg]
            calls = [ToolCall("arm.action",{"name":key}) for key in keys]
        elif cmd == "preset" and isinstance(arg,str) and arg in self.catalog:
            label = self.catalog[arg]["label"]
            calls = [ToolCall("arm.preset",dict(id=arg))]
        elif (cmd == "light" and isinstance(arg, dict) and set(arg) == {"brightness", "cct"}
              and valid_light(**arg)):
            label = "调整灯光"
            calls = [ToolCall("light.set",arg)]
        elif cmd == "focus" and type(arg) is int and arg in FOCUS_COMMANDS:
            label = f"聚光 {arg}"
            calls = [ToolCall("arm.focus",dict(value=arg))]
        elif cmd == "nudge_spot":
            if not isinstance(arg, dict) or "tool" in arg:
                raise HTTPException(400,"微调参数无效")
            try:
                move = Nudge.model_validate({"tool":cmd, **arg})
            except ValueError as exc:
                raise HTTPException(400,"微调参数无效") from exc
            label = "光斑微调"
            calls = [ToolCall("arm.nudge_spot",move.model_dump(exclude={"tool"}))]
        elif cmd == "center_spot":
            label = "回到物品中心"
            calls = [ToolCall("arm.center_spot",{})]
        elif cmd == "sync":
            label = "同步舵机"
        else:
            raise HTTPException(400,"未支持的展示操作")
        with self.lock:
            if not self.active or self.busy or self.rt.notice_busy or self.rt._utter_lock.locked():
                raise HTTPException(409,"正在执行，请稍候")
            online = bool(self.panel.cache.snapshot().get("online"))
            if not online and not scene and cmd != "sync":
                raise HTTPException(503,"主控离线，请检查台灯供电和网络")
            self.busy = True
            self.cancel = threading.Event()
            self.log(f"执行中 · {label}")
            epoch = getattr(self.rt.link,"motion_epoch",None)
            threading.Thread(target=self.run,args=(arg,label,scene,calls,online,epoch,self.cancel),
                             daemon=True,name="phone-demo").start()
        return dict(ok=True,message="已接收 · "+label)

    def run(self,arg,label,scene,calls,online,epoch,cancel):
        rt = self.rt
        voice = rt.voice
        resume = captured = locked = False
        try:
            if scene:
                captured = rt._capture.acquire(False)
                if not captured:
                    raise RuntimeError("麦克风忙，请结束录音再试")
                resume = bool(voice and voice._thread and voice._thread.is_alive())
                if resume:
                    voice.stop()
                    if voice._thread.is_alive():
                        raise RuntimeError("正在结束聆听，请稍后再试")
            locked = rt._utter_lock.acquire(False)
            if not locked:
                raise RuntimeError("正在处理其他指令")
            if cancel.is_set():
                return
            if scene:
                # 固定文案在本机合成，不修改感知记录，不请求云端决策。
                with WindowsSpeaker(natural=False) as speaker:
                    if cancel.is_set():
                        return
                    if online and arg in performances.SHOWS:
                        def active():
                            return self.active and not cancel.is_set() and not rt._stop.is_set()
                        result = performances.perform(rt, arg, speaker, epoch, active, self.log)
                        if active():
                            self.log(f"{label}完成 · {result}")
                        return
                    speaker.speak(scene[2])
                if not online:
                    self.log(f"{label}已播报，设备离线，未做动作", False)
                    return
            if cancel.is_set() or not self.active:
                return
            if not calls:
                with rt.link.motion_sequence(epoch):
                    rt.link._check_sequence()
                    rt.link.sync()
                    if not rt.link.last_ok:
                        raise RuntimeError("同步未确认")
            else:
                if calls[0].name == "arm.preset":
                    rt.selected_presets = self.catalog
                plan = Plan(calls)
                rt.execute(plan,epoch=epoch)
                if not plan._records or not plan._records[-1].ok:
                    raise RuntimeError(plan._records[-1].detail if plan._records else "未收到执行结果")
                if calls[0].name in ("arm.nudge_spot","arm.center_spot"):
                    label = plan._records[-1].detail
            if not cancel.is_set():
                self.log(f"{label} · 主控已确认")
        except Exception as exc:
            if not cancel.is_set():
                self.log(f"{label}失败 · {str(exc)[:120]}",False)
        finally:
            if locked:
                rt._utter_lock.release()
            if captured:
                rt._capture.release()
            try:
                if resume and not rt._stop.is_set() and not voice._thread.is_alive():
                    voice.start()
            except Exception as exc:
                self.panel.hub.log("SHOW",f"恢复聆听失败 {exc}",level="warn")
            finally:
                self.busy = False

    def build(self):
        app = FastAPI(docs_url=None,redoc_url=None,openapi_url=None)
        @app.middleware("http")
        async def guard(request,call_next):
            try:
                peer = ipaddress.ip_address(request.client.host)
            except (ValueError,AttributeError):
                return PlainTextResponse("地址无效",403)
            if (not self.active or peer not in self.network or request.headers.get("host") != self.host
                    or request.headers.get("origin", self.url[:-1]) != self.url[:-1]):
                return PlainTextResponse("请使用电脑显示的地址",403)
            if request.url.path not in ("/","/pair"):
                key = request.headers.get("x-show-key","")
                if not key.isascii() or not secrets.compare_digest(key,self.token):
                    return PlainTextResponse("请重新配对",401)
                self.last_client = time.monotonic()
            res = await call_next(request)
            res.headers["Cache-Control"] = "no-store"
            res.headers["Referrer-Policy"] = "no-referrer"
            res.headers["Content-Security-Policy"] = ("default-src 'self'; script-src 'unsafe-inline'; "
                "style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
            return res

        @app.get("/")
        def home():
            return HTMLResponse((STATIC/"remote.html").read_text(encoding="utf8"))

        @app.post("/pair")
        async def pair(request: Request):
            pin = request.headers.get("x-show-pin","")
            now = time.monotonic()
            while self.attempts and now-self.attempts[0]>60:
                self.attempts.popleft()
            if len(self.attempts)>=8:
                raise HTTPException(429,"尝试次数过多，请稍后重试")
            if not pin.isascii() or not secrets.compare_digest(pin,self.pin):
                self.attempts.append(now)
                raise HTTPException(403,"配对码错误")
            return {"key":self.token}

        @app.get("/state")
        def state():
            return self.state()

        @app.post("/do")
        def command(body:dict):
            return self.submit(body.get("cmd"),body.get("arg"))
        return app



class ShowService:
    """电脑端决定在哪个网卡开放手机服务，关闭即使已配对的手机失效。"""
    def __init__(self,panel):
        self.panel = panel
        self.device = (panel.cfg.get("device") or {}).get("host","")
        self.port = int(panel.panel_cfg.get("show_port",8088))
        self.remote = self.server = self.thread = None
        self.lock = threading.RLock()

    def stop(self):
        with self.lock:
            if self.remote:
                self.remote.active = False
                self.remote.cancel.set()
                self.server.should_exit = True
                self.thread.join(2)
                self.remote = None
                self.panel.hub.log("SHOW","已关闭手机遥控")

    def info(self):
        with self.lock:
            r = self.remote
            return dict(interfaces=interfaces(self.device),device=self.device,
                        unified=bool(self.panel.panel_cfg.get("unified")),
                        online=bool(self.panel.cache.snapshot().get("online")),
                        address=r.url if r else "",pin=r.pin if r else "",
                        code=r.code if r else "",ip=r.address["ip"] if r else "",
                        paired=bool(r and time.monotonic()-r.last_client<5))

    def auto_start(self):
        try:
            found = next((i for i in interfaces(self.device) if i["matches"]), None)
            if not found:
                print("[show] 请连接台灯热点，在手机遥控页选择网卡并开启。",flush=True)
                return
            info = self.start(found["ip"])
            print("[show] 手机地址", info["address"], "配对码请看本机手机遥控页",flush=True)
        except Exception as exc:
            self.panel.hub.log("SHOW",f"请在配对页重试：{exc}", level="warn")
            print("[show] 自动开启失败，请在配对页重试", exc, flush=True)

    def start(self,ip):
        with self.lock:
            selected = next((i for i in interfaces(self.device) if i["ip"]==ip),None)
            if not selected:
                raise HTTPException(400,"请选择当前局域网网卡")
            self.stop()
            r = Remote(self.panel,selected,self.port)
            import cv2
            for _ in range(6):
                uri = r.url+"#"+r.pin
                image = qr(uri)
                if cv2.QRCodeDetector().detectAndDecode(image)[0] == uri or _ == 5:
                    r.code = "data:image/png;base64," + base64.b64encode(cv2.imencode(".png",image)[1]).decode()
                    break
                r.pin = pairing_pin()
            sock = socket.socket(socket.AF_INET,socket.SOCK_STREAM)
            try:
                sock.bind((ip,self.port))
                sock.listen()
            except OSError as exc:
                sock.close()
                raise HTTPException(409,"手机服务端口无法使用，请检查网卡或端口占用") from exc
            cfg = uvicorn.Config(r.app,host=ip,port=self.port,log_level="warning",ws="none",
                                 access_log=False,proxy_headers=False,lifespan="off")
            server = uvicorn.Server(cfg)
            thread = threading.Thread(target=server.run,kwargs={"sockets":[sock]},daemon=True)
            thread.start()
            end = time.monotonic()+4
            while not server.started and thread.is_alive() and time.monotonic()<end:
                time.sleep(.03)
            if not server.started:
                server.should_exit = True
                sock.close()
                raise HTTPException(503,"手机服务启动失败")
            self.server,self.thread,self.remote = server,thread,r
            self.panel.hub.log("SHOW","手机遥控已启动 "+r.url)
            return self.info()

    def mount(self,app):
        def local(req):
            if req.client.host not in ("127.0.0.1","::1","testclient"):
                raise HTTPException(403,"配对仅限本机")

        @app.get("/show")
        def show_page(request:Request):
            local(request)
            html = (STATIC/"pair.html").read_text(encoding="utf8")
            return HTMLResponse(html.replace("__PANEL_TOKEN__",self.panel.token),
                                headers={"Cache-Control":"no-store"})

        @app.get("/api/show")
        def config(request:Request):
            local(request)
            return self.info()

        @app.post("/api/show")
        def control(request:Request,body:dict):
            local(request)
            if body.get("quit") is True:
                if not self.panel.panel_cfg.get("unified"):
                    raise HTTPException(403, "请在原启动窗口退出")
                self.stop()
                self.panel.rt.stop()
                return {"closed":True}
            if body.get("stop") is True:
                self.stop()
                return self.info()
            return self.start(body.get("ip"))
