"""Read the camera's time, encoder config and imaging settings over ONVIF."""
import re
import socket

HOST = "192.168.1.10"
PORT = 8899


def soap(inner, path="/onvif/device_service", timeout=8.0):
    body = ('<?xml version="1.0" encoding="UTF-8"?>'
            '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope">'
            f"<s:Body>{inner}</s:Body></s:Envelope>")
    raw = body.encode("utf-8")
    req = (f"POST {path} HTTP/1.0\r\nHost: {HOST}:{PORT}\r\n"
           "Content-Type: application/soap+xml; charset=utf-8\r\n"
           f"Content-Length: {len(raw)}\r\n\r\n").encode() + raw
    s = socket.create_connection((HOST, PORT), timeout=timeout)
    s.settimeout(timeout)
    try:
        s.sendall(req)
        data = b""
        while True:
            c = s.recv(8192)
            if not c:
                break
            data += c
            if b"</s:Envelope>" in data:
                break
    finally:
        s.close()
    return data.decode("utf-8", "replace")


def pretty(resp, limit=1500):
    flat = re.sub(r">\s*<", "><", resp)
    flat = flat[flat.find("<s:Body>"):]
    return flat.replace("><", ">\n<")[:limit]


print("== GetSystemDateAndTime ==")
r = soap('<GetSystemDateAndTime xmlns="http://www.onvif.org/ver10/device/wsdl"/>')
print(pretty(r, 900))

print("\n== GetVideoEncoderConfigurations (media) ==")
r = soap('<GetVideoEncoderConfigurations xmlns="http://www.onvif.org/ver10/media/wsdl"/>',
         "/onvif/media_service")
for tag in ("token", "Name", "Encoding", "Width", "Height", "FrameRateLimit",
            "BitrateLimit", "GovLength", "EncodingInterval"):
    vals = re.findall(rf"<[^>]*{tag}[^>]*>(.*?)</", r)
    if vals:
        print(f"  {tag}: {vals[:6]}")
if "Fault" in r:
    m = re.search(r"<[^>]*Text[^>]*>(.*?)</", r)
    print("  fault:", m.group(1) if m else r[-200:])

print("\n== GetImagingSettings ==")
r = soap('<GetImagingSettings xmlns="http://www.onvif.org/ver20/imaging/wsdl">'
         "<VideoSourceToken>V_SRC_000</VideoSourceToken></GetImagingSettings>",
         "/onvif/imaging_service")
print(pretty(r, 1400))

print("\n== GetOptions (imaging) ==")
r = soap('<GetOptions xmlns="http://www.onvif.org/ver20/imaging/wsdl">'
         "<VideoSourceToken>V_SRC_000</VideoSourceToken></GetOptions>",
         "/onvif/imaging_service")
print(pretty(r, 1800))
