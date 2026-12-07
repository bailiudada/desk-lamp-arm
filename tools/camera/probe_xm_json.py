"""Brute-force the JSON body shape the XM firmware expects, then look for WiFi config."""
import http.client
import json
import re
import socket

HOST = "192.168.1.10"


def post_json(path, obj, timeout=6):
    body = json.dumps(obj).encode()
    conn = http.client.HTTPConnection(HOST, 80, timeout=timeout)
    try:
        conn.request("POST", path, body=body,
                     headers={"Content-Type": "application/json", "Content-Length": str(len(body))})
        r = conn.getresponse()
        return r.status, r.read()
    except Exception as e:
        return 0, f"ERR {e}".encode()
    finally:
        conn.close()


def post_raw(path, raw, ctype="application/json", timeout=6):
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


LOGIN_SHAPES = [
    {"User": "admin", "Password": ""},
    {"user": "admin", "password": ""},
    {"UserName": "admin", "PassWord": ""},
    {"userName": "admin", "passWord": ""},
    {"loginuse": "admin", "loginpas": ""},
    {"username": "admin", "password": ""},
    {"Account": "admin", "Password": ""},
    {"cmd": "Login", "user": "admin", "password": ""},
    {"name": "admin", "pwd": ""},
]

print("== login.cgi JSON shapes ==")
for shape in LOGIN_SHAPES:
    st, data = post_json("/cgi-bin/login.cgi", shape)
    text = data.decode("utf-8", "replace").replace("\n", " ")[:160]
    print(f"  {json.dumps(shape, ensure_ascii=False):<60} -> {st} {text}")

print("\n== empty object on other endpoints ==")
for ep in ["get_status.cgi", "get_config.cgi", "get_device_info.cgi", "get_version.cgi",
           "get_wifi.cgi", "wifi.cgi", "get_net_cfg.cgi", "snapshot.cgi"]:
    st, data = post_json(f"/cgi-bin/{ep}", {})
    text = data.decode("utf-8", "replace").replace("\n", " ")[:160]
    print(f"  {ep:<24} -> {st} {text}")

print("\n== raw non-JSON body (to see if parser complains differently) ==")
for raw in [b"{}", b"null", b'{"name":"Wifi"}', b'{"Name":"Wifi"}', b'{"cmd":"getConfig","name":"Wifi"}']:
    st, data = post_raw("/cgi-bin/get_config.cgi", raw)
    text = data.decode("utf-8", "replace").replace("\n", " ")[:160]
    print(f"  {raw!r:<40} -> {st} {text}")


# ---------- ONVIF network interfaces ----------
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
for tag in ("token", "Enabled", "Info", "IPv4Address", "DHCP", "HwAddress", "MTU"):
    for m in re.finditer(rf'{tag}="?([^">\s]*)"?[^>]*>([^<]*)<', r)[:0]:
        pass
print("  raw (trimmed):")
for line in re.sub(r">\s*<", "><", r).replace("><", ">\n<").splitlines():
    if any(k in line for k in ("token=", "Enabled", "HwAddress", "IPv4Address", "DHCP", "InterfaceType", "WLAN")):
        print("   ", line.strip()[:160])
if "Fault" in r:
    m = re.search(r"<[^>]*Text[^>]*>(.*?)</", r)
    print("  fault:", m.group(1) if m else r[:200])
