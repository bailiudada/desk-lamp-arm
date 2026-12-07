"""Find the working RTSP path and query ONVIF media profiles for 192.168.1.10."""
import base64
import re
import socket

IP = "192.168.1.10"


def rtsp_describe(url, user=None, pwd=None, timeout=3.0):
    host_port = url.split("/")[2]
    host = host_port.split(":")[0]
    port = int(host_port.split(":")[1]) if ":" in host_port else 554
    req = f"DESCRIBE {url} RTSP/1.0\r\nCSeq: 1\r\nAccept: application/sdp\r\n"
    if user is not None:
        token = base64.b64encode(f"{user}:{pwd}".encode()).decode()
        req += f"Authorization: Basic {token}\r\n"
    req += "User-Agent: probe\r\n\r\n"
    try:
        s = socket.create_connection((host, port), timeout=timeout)
        s.settimeout(timeout)
        s.sendall(req.encode())
        data = b""
        while len(data) < 8192:
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
            if b"\r\n\r\n" in data:
                head = data.split(b"\r\n\r\n")[0]
                if b"Content-Length" in head:
                    cl = int(re.search(rb"Content-Length:\s*(\d+)", head).group(1))
                    if len(data.split(b"\r\n\r\n", 1)[1]) >= cl:
                        break
                else:
                    break
        s.close()
        return data.decode("latin-1", "replace")
    except Exception as e:
        return f"ERR {e}"


CANDIDATES = [
    "/",
    "/11",
    "/12",
    "/live/ch00_0",
    "/live/ch01_0",
    "/av0_0",
    "/h264",
    "/onvif1",
    "/onvif2",
    "/user=admin&password=&channel=1&stream=0.sdp?",
    "/user=admin&password=&channel=1&stream=1.sdp?",
    "/user=admin_password=_channel=1_stream=0.sdp?real_stream",
    "/cam/realmonitor?channel=1&subtype=0",
    "/Streaming/Channels/101",
    "/Streaming/Channels/102",
    "/media/video1",
    "/video1",
    "/stream1",
]

print("== RTSP DESCRIBE, no credentials ==")
ok = []
for path in CANDIDATES:
    url = f"rtsp://{IP}:554{path}"
    resp = rtsp_describe(url)
    first = resp.split("\r\n")[0] if not resp.startswith("ERR") else resp
    has_sdp = "m=video" in resp
    print(f"  {path:<50} -> {first[:70]}")
    if has_sdp:
        ok.append(url)
        sdp = resp.split("\r\n\r\n", 1)[1] if "\r\n\r\n" in resp else ""
        for ln in sdp.splitlines():
            if ln.startswith(("m=", "a=rtpmap", "a=control", "a=framesize")):
                print(f"        {ln}")

if ok:
    print("\nWORKING (no auth):", ok)
else:
    print("\nno anonymous stream; try credentials next")


def onvif_call(action_body, service="device_service", timeout=5.0):
    body = (
        '<?xml version="1.0" encoding="UTF-8"?>'
        '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope">'
        f"<s:Body>{action_body}</s:Body></s:Envelope>"
    )
    req = (
        f"POST /onvif/{service} HTTP/1.0\r\nHost: {IP}:8899\r\n"
        "Content-Type: application/soap+xml; charset=utf-8\r\n"
        f"Content-Length: {len(body.encode())}\r\n\r\n{body}"
    )
    try:
        s = socket.create_connection((IP, 8899), timeout=timeout)
        s.settimeout(timeout)
        s.sendall(req.encode())
        data = b""
        while len(data) < 16384:
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
        s.close()
        return data.decode("utf-8", "replace")
    except Exception as e:
        return f"ERR {e}"


print("\n== ONVIF GetDeviceInformation ==")
r = onvif_call(
    '<GetDeviceInformation xmlns="http://www.onvif.org/ver10/device/wsdl"/>'
)
for tag in ("Manufacturer", "Model", "FirmwareVersion", "SerialNumber", "HardwareId"):
    m = re.search(rf"<[^>]*{tag}[^>]*>(.*?)</", r)
    print(f"  {tag}: {m.group(1) if m else '?'}")
if "Fault" in r:
    fault = re.search(r"<[^>]*Text[^>]*>(.*?)</", r)
    print(f"  fault: {fault.group(1) if fault else r[:200]}")

print("\n== ONVIF GetProfiles ==")
r = onvif_call(
    '<GetProfiles xmlns="http://www.onvif.org/ver10/media/wsdl"/>', service="media_service"
)
tokens = re.findall(r'token="([^"]+)"', r)
print(f"  profile tokens: {tokens}")
for m in re.finditer(r"<[^>]*Resolution[^>]*>\s*<[^>]*Width[^>]*>(\d+)<.*?<[^>]*Height[^>]*>(\d+)<", r, re.S):
    print(f"  resolution: {m.group(1)}x{m.group(2)}")
m = re.search(r"<[^>]*Encoding[^>]*>(\w+)<", r)
if m:
    print(f"  encoding: {m.group(1)}")
if "Fault" in r:
    fault = re.search(r"<[^>]*Text[^>]*>(.*?)</", r)
    print(f"  fault: {fault.group(1) if fault else r[:300]}")
