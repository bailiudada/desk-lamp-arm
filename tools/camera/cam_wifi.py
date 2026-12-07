"""Configure the camera's WiFi over the ONVIF Dot11 (WLAN) service.

Usage:
    python cam_wifi.py status
    python cam_wifi.py scan
    python cam_wifi.py set "SSID" "PASSWORD"
"""
import re
import socket
import sys
import time

HOST = "192.168.1.10"
PORT = 8899
PATH = "/onvif/device_service"
NS = "http://www.onvif.org/ver10/network/wsdl"


def soap(inner, timeout=15.0):
    body = ('<?xml version="1.0" encoding="UTF-8"?>'
            '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope">'
            f"<s:Body>{inner}</s:Body></s:Envelope>")
    raw = body.encode("utf-8")
    req = (f"POST {PATH} HTTP/1.0\r\nHost: {HOST}:{PORT}\r\n"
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


def faults(resp):
    if "<s:Fault>" in resp or "Fault>" in resp:
        m = re.search(r"<[^>]*Text[^>]*>(.*?)</", resp)
        return m.group(1) if m else resp[-300:]
    return None


def status():
    for token in ("wlan0", "eth0", ""):
        inner = (f'<GetDot11Status xmlns="{NS}">'
                 f"<InterfaceToken>{token}</InterfaceToken></GetDot11Status>")
        r = soap(inner)
        f = faults(r)
        if f:
            print(f"  token={token!r:<8} fault: {f[:100]}")
            continue
        print(f"  token={token!r} OK")
        for tag in ("SSID", "Mode", "SignalStrength", "ActiveConfigAlias", "BSSID"):
            m = re.search(rf"<[^>]*{tag}[^>]*>(.*?)</", r)
            if m:
                print(f"      {tag}: {m.group(1)}")
        return token
    return None


def scan(token):
    inner = (f'<ScanAvailableDot11Networks xmlns="{NS}">'
             f"<InterfaceToken>{token}</InterfaceToken></ScanAvailableDot11Networks>")
    r = soap(inner, timeout=30.0)
    f = faults(r)
    if f:
        print("  fault:", f[:200])
        return []
    nets = re.findall(r"<[^>]*Dot11AvailableNetworks[^>]*>(.*?)</[^>]*Dot11AvailableNetworks>", r, re.S)
    out = []
    for n in nets:
        ssid = re.search(r"<[^>]*SSID[^>]*>(.*?)</", n)
        auth = re.search(r"<[^>]*AuthAndEncryptionMode[^>]*>(.*?)</", n)
        sig = re.search(r"<[^>]*SignalStrength[^>]*>(.*?)</", n)
        bss = re.search(r"<[^>]*BSSID[^>]*>(.*?)</", n)
        out.append({
            "ssid": ssid.group(1) if ssid else "",
            "auth": auth.group(1) if auth else "",
            "signal": sig.group(1) if sig else "",
            "bssid": bss.group(1) if bss else "",
        })
    for n in out:
        print(f"    {n['ssid']!r:<28} {n['auth']:<10} signal={n['signal']:<5} {n['bssid']}")
    return out


def set_wifi(token, ssid, passphrase):
    inner = (
        f'<SetDot11Configuration xmlns="{NS}">'
        f"<InterfaceToken>{token}</InterfaceToken>"
        "<Dot11Configuration>"
        f"<tt:SSID>{ssid}</tt:SSID>"
        "<tt:Mode>Infrastructure</tt:Mode>"
        "<tt:Alias>wlan0</tt:Alias>"
        "<tt:Priority>1</tt:Priority>"
        "<tt:Security>"
        "<tt:Mode>PSK</tt:Mode>"
        "<tt:Algorithm>CCMP</tt:Algorithm>"
        "<tt:PSK>"
        f"<tt:Passphrase>{passphrase}</tt:Passphrase>"
        "</tt:PSK>"
        "</tt:Security>"
        "</Dot11Configuration>"
        "</SetDot11Configuration>"
    )
    # the tt: prefix needs the schema namespace declared on the envelope
    r = soap(inner)
    return r


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "status"
    print(f"== {cmd} ==")
    if cmd == "status":
        status()
    elif cmd == "scan":
        tok = status() or "wlan0"
        print("\n== scan ==")
        scan(tok)
    elif cmd == "set":
        if len(sys.argv) < 4:
            print("usage: cam_wifi.py set SSID PASSWORD")
            return
        ssid, pw = sys.argv[2], sys.argv[3]
        tok = status() or "wlan0"
        print(f"\n== setting SSID={ssid!r} on {tok} ==")
        r = set_wifi(tok, ssid, pw)
        f = faults(r)
        if f:
            print("  FAULT:", f[:300])
            print("  raw:", r[:600])
        else:
            print("  accepted:", r[r.find("<s:Body>"):][:200])
        print("\n== status after ==")
        for i in range(6):
            time.sleep(4)
            print(f"  ...{4*(i+1)}s")
            status()


if __name__ == "__main__":
    main()
