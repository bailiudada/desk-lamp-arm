"""Probe the XM (NetSurveillance) JSON CGI API on 192.168.1.10 to find the WiFi config endpoint.

Firmware answers GET-only endpoints with {"Ret":136,"Tip":"Not support GET method"},
so everything is tried as POST with a form body.
"""
import http.client
import json
import urllib.parse

HOST = "192.168.1.10"

ENDPOINTS = [
    "login.cgi", "logout.cgi", "get_status.cgi", "snapshot.cgi",
    "get_config.cgi", "set_config.cgi", "dev_config.cgi", "get_dev_config.cgi",
    "get_wifi.cgi", "op_wifi.cgi", "wifi.cgi", "wifiscan.cgi",
    "get_wifi_list.cgi", "set_wifi.cgi", "get_wlan_cfg.cgi", "set_wlan_cfg.cgi",
    "param.cgi", "get_param.cgi", "set_param.cgi",
    "net_cfg.cgi", "get_net_cfg.cgi", "check_user.cgi",
    "get_device_info.cgi", "devicediscovery.cgi", "get_version.cgi",
    "get_net_info.cgi", "set_net_info.cgi", "reboot.cgi",
]


def post(path, body, ctype="application/x-www-form-urlencoded", cookie=None):
    conn = http.client.HTTPConnection(HOST, 80, timeout=6)
    headers = {"Content-Type": ctype, "Content-Length": str(len(body))}
    if cookie:
        headers["Cookie"] = cookie
    try:
        conn.request("POST", path, body=body, headers=headers)
        r = conn.getresponse()
        data = r.read()
        return r.status, dict(r.getheaders()), data
    except Exception as e:
        return 0, {}, f"ERR {e}".encode()
    finally:
        conn.close()


def show(tag, status, headers, data, limit=220):
    text = data.decode("utf-8", "replace").replace("\r", " ").replace("\n", " ")
    ctype = headers.get("Content-Type", "")
    print(f"  [{tag}] {status} {len(data)}B {ctype}")
    print(f"        {text[:limit]}")


print("== POST probe, empty body ==")
hits = []
for ep in ENDPOINTS:
    st, hd, data = post(f"/cgi-bin/{ep}", "")
    if st == 200 and len(data) > 0:
        hits.append(ep)
        show(ep, st, hd, data)
    elif st not in (404, 0):
        text = data.decode("utf-8", "replace")[:80]
        print(f"  [{ep}] {st} {len(data)}B  {text}")

print("\n== login attempts ==")
for body in [
    "loginuse=admin&loginpas=",
    "loginuse=admin&loginpas=admin",
    "user=admin&pwd=",
]:
    st, hd, data = post("/cgi-bin/login.cgi", body)
    show(body, st, hd, data, 300)
    if "Set-Cookie" in hd:
        print("        cookie:", hd["Set-Cookie"])
