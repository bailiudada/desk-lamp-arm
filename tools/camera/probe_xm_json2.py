"""Find the action-key convention of the XM JSON API, then read network config."""
import http.client
import json
import re
import socket

HOST = "192.168.1.10"


def post(path, raw, ctype="application/json", timeout=5):
    if isinstance(raw, dict):
        raw = json.dumps(raw).encode()
    conn = http.client.HTTPConnection(HOST, 80, timeout=timeout)
    try:
        conn.request("POST", path, body=raw,
                     headers={"Content-Type": ctype, "Content-Length": str(len(raw))})
        r = conn.getresponse()
        return r.status, r.read()
    except Exception as e:
        return 0, f"ERR {e}".encode()
    finally:
        conn.close()


def line(tag, st, data, limit=130):
    text = data.decode("utf-8", "replace").replace("\n", " ").replace("\r", " ")
    print(f"  {tag:<58} -> {st} {text[:limit]}")


PATHS = ["/cgi-bin/login.cgi", "/cgi-bin/api.cgi", "/api.cgi", "/json.cgi",
         "/cgi-bin/xm.cgi", "/cgi-bin/get_config.cgi"]

SHAPES = [
    {"method": "login", "user": "admin", "password": ""},
    {"Method": "Login", "User": "admin", "Password": ""},
    {"action": "login", "user": "admin", "password": ""},
    {"func": "login", "user": "admin", "password": ""},
    {"cmd": "login", "user": "admin", "password": ""},
    {"type": "login", "user": "admin", "password": ""},
    {"op": "login", "user": "admin", "password": ""},
    {"method": "GetConfig", "name": "Wifi"},
    {"method": "getConfig", "Name": "Wifi"},
    {"method": "getDeviceInfo"},
]

print("== action-key matrix ==")
for path in PATHS:
    print(f"-- {path}")
    for shape in SHAPES:
        st, data = post(path, shape)
        if st == 0:
            continue
        text = data.decode("utf-8", "replace")[:80]
        # skip the two generic rejections so real hits stand out
        if "Not support" in text or "Invalid Json" in text or "404" in text:
            continue
        line(json.dumps(shape, ensure_ascii=False), st, data)

print("\n== all responses on /cgi-bin/api.cgi (verbose) ==")
for shape in SHAPES[:4]:
    st, data = post("/cgi-bin/api.cgi", shape)
    line(json.dumps(shape, ensure_ascii=False), st, data)


# ---------- ONVIF ----------
def onvif(action_body, service="device_service", timeout=6):
    body = ('<?xml version="1.0" encoding="UTF-8"?>'
            '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope">'
            f"<s:Body>{action_body}</s:Body></s:Envelope>")
    req = (f"POST /onvif/{service} HTTP/1.0\r\nHost: {HOST}:8899\r\n"
           "Content-Type: application/soap+xml; charset=utf-8\r\n"
           f"Content-Length: {len(body.encode())}\r\n\r\n{body}")
    try:
        s = socket.create_connection((HOST, 8899), timeout=timeout)
        s.settimeout(timeout)
        s.sendall(req.encode())
        data = b""
        while len(data) < 32768:
            chunk = s.recv(8192)
            if not chunk:
                break
            data += chunk
        s.close()
        return data.decode("utf-8", "replace")
    except Exception as e:
        return f"ERR {e}"


print("\n== ONVIF GetNetworkInterfaces ==")
r = onvif('<GetNetworkInterfaces xmlns="http://www.onvif.org/ver10/device/wsdl"/>')
flat = re.sub(r">\s*<", "><", r).replace("><", ">\n<")
keys = ("token=", "Enabled", "HwAddress", "IPv4Address", "DHCP", "InterfaceType", "Info")
for ln in flat.splitlines():
    if any(k in ln for k in keys):
        print("   ", ln.strip()[:150])
if "Fault" in r:
    m = re.search(r"<[^>]*Text[^>]*>(.*?)</", r)
    print("  fault:", (m.group(1) if m else r[:200]))
