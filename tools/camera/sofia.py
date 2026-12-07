"""Minimal XM 'Sofia' protocol client on port 34567 (read-only).

Frame: 0xFF 0x00 0x00 0x00 | uint32 LE payload length | payload
Reply: 0xFF | status byte | uint32 LE payload length | payload
"""
import socket
import struct
import sys

HOST = "192.168.1.10"
PORT = 34567
HEAD = b"\xff\x00\x00\x00"


def talk(payload: str, timeout=6.0) -> bytes:
    data = payload.encode("utf-8")
    sock = socket.create_connection((HOST, PORT), timeout=timeout)
    sock.settimeout(timeout)
    try:
        sock.sendall(HEAD + struct.pack("<I", len(data)) + data)
        hdr = b""
        while len(hdr) < 8:
            chunk = sock.recv(8 - len(hdr))
            if not chunk:
                raise RuntimeError("connection closed before header")
            hdr += chunk
        status = hdr[1]
        length = struct.unpack("<I", hdr[4:8])[0]
        body = b""
        while len(body) < length:
            chunk = sock.recv(min(65536, length - len(body)))
            if not chunk:
                break
            body += chunk
        if status != 0:
            raise RuntimeError(f"status byte {status}, body={body[:200]!r}")
        return body
    finally:
        sock.close()


def body(inner: str) -> str:
    return ('<?xml version="1.0" encoding="UTF-8"?><body>' + inner + "</body>")


def main():
    print("== LoginUser ==")
    try:
        r = talk(body('<LoginUser version="1.0.0"><UserName>admin</UserName>'
                      "<Password></Password></LoginUser>"))
        print("  ", r.decode("utf-8", "replace")[:300])
    except Exception as e:
        print("   FAILED:", e)
        return

    print("\n== GetDeviceInfo ==")
    try:
        r = talk(body('<GetDeviceInfo version="1.0.0"></GetDeviceInfo>'))
        text = r.decode("utf-8", "replace")
        print("   length:", len(text))
        # print the parts that hint at wireless capability
        import re
        for tag in ("DeviceType", "Model", "SoftwareVersion", "HardwareVersion",
                    "Wifi", "WIFI", "Wireless", "NetPort", "SupportWifi"):
            for m in re.finditer(rf"<[^>]*{tag}[^>]*>(.*?)</", text, re.S):
                print(f"   {tag}: {m.group(1)[:120]}")
        print("\n   --- raw (first 1200) ---")
        print(text[:1200])
    except Exception as e:
        print("   FAILED:", e)


if __name__ == "__main__":
    main()
