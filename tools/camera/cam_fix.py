"""Fix the camera clock (manual UTC) and raise sharpness over ONVIF."""
import datetime
import re
import socket

HOST = "192.168.1.10"
PORT = 8899


def soap(inner, path="/onvif/device_service", timeout=10.0):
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


def fault_of(r):
    if "<s:Fault>" in r or "Fault>" in r:
        m = re.search(r"<[^>]*Text[^>]*>(.*?)</", r)
        return m.group(1) if m else r[-200:]
    return None


# ---- 1. clock: switch to manual and write the real UTC time ----
now = datetime.datetime.now(datetime.timezone.utc)
print(f"setting camera clock to {now:%Y-%m-%d %H:%M:%S} UTC")
r = soap(
    '<SetSystemDateAndTime xmlns="http://www.onvif.org/ver10/device/wsdl">'
    "<DateTimeType>Manual</DateTimeType>"
    "<DaylightSavings>false</DaylightSavings>"
    "<TimeZone><TZ>CST-8</TZ></TimeZone>"
    "<UTCDateTime>"
    f"<Time><Hour>{now.hour}</Hour><Minute>{now.minute}</Minute><Second>{now.second}</Second></Time>"
    f"<Date><Year>{now.year}</Year><Month>{now.month}</Month><Day>{now.day}</Day></Date>"
    "</UTCDateTime>"
    "</SetSystemDateAndTime>"
)
f = fault_of(r)
print("  ", "FAULT: " + f[:160] if f else "accepted")

r = soap('<GetSystemDateAndTime xmlns="http://www.onvif.org/ver10/device/wsdl"/>')
g = lambda t: (re.search(rf"<[^>]*{t}[^>]*>(.*?)</", r) or [None, "?"])[1]
print(f"  now: {g('Year')}-{g('Month')}-{g('Day')} "
      f"{g('Hour')}:{g('Minute')}:{g('Second')} UTC, type={g('DateTimeType')}, tz={g('TZ')}")

# ---- 2. imaging: sharpness 10 -> 55, contrast 50 -> 55 ----
print("\nraising sharpness 10 -> 55, contrast 50 -> 55")
r = soap(
    '<SetImagingSettings xmlns="http://www.onvif.org/ver20/imaging/wsdl">'
    "<VideoSourceToken>V_SRC_000</VideoSourceToken>"
    "<ImagingSettings>"
    "<tt:Sharpness>55.0</tt:Sharpness>"
    "<tt:Contrast>55.0</tt:Contrast>"
    "</ImagingSettings>"
    "</SetImagingSettings>",
    "/onvif/imaging_service",
)
f = fault_of(r)
print("  ", "FAULT: " + f[:200] if f else "accepted")

r = soap('<GetImagingSettings xmlns="http://www.onvif.org/ver20/imaging/wsdl">'
         "<VideoSourceToken>V_SRC_000</VideoSourceToken></GetImagingSettings>",
         "/onvif/imaging_service")
for tag in ("Sharpness", "Contrast", "Brightness", "ColorSaturation"):
    m = re.search(rf"<[^>]*{tag}[^>]*>(.*?)</", r)
    print(f"  {tag}: {m.group(1) if m else '?'}")
