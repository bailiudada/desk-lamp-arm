"""Probe the IP camera at 192.168.1.10: full TCP sweep + service banners + ONVIF discovery.

Run with no admin rights. The host already has a /32 route to the camera on the
USB NIC, so plain sockets reach it.
"""
import asyncio
import socket
import struct
import sys
import time

TARGET = "192.168.1.10"
LOCAL_IP = "192.168.1.100"
HIGH_PORTS = [10554, 18000, 19000, 20000, 25000, 30000, 34567, 34568, 37777,
              50000, 554, 8554, 3702, 8000, 8080, 8081, 8082, 8899, 9000, 9999]


async def probe(ip, port, timeout=1.2):
    try:
        fut = asyncio.open_connection(ip, port, limit=4096)
        r, w = await asyncio.wait_for(fut, timeout=timeout)
    except Exception:
        return None
    banner = b""
    try:
        banner = await asyncio.wait_for(r.read(256), timeout=1.0)
    except Exception:
        pass
    w.close()
    return banner


def http_get(ip, port, path="/", timeout=2.5):
    """Minimal HTTP/1.0 GET, returns (status_line, headers_dict, body_head)."""
    try:
        s = socket.create_connection((ip, port), timeout=timeout)
        s.settimeout(timeout)
        req = (
            f"GET {path} HTTP/1.0\r\nHost: {ip}:{port}\r\n"
            "User-Agent: Mozilla/5.0\r\nAccept: */*\r\n\r\n"
        ).encode()
        s.sendall(req)
        data = b""
        while len(data) < 8192:
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
        s.close()
        head, _, body = data.partition(b"\r\n\r\n")
        lines = head.decode("latin-1", "replace").split("\r\n")
        hdrs = {}
        for ln in lines[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                hdrs[k.strip().lower()] = v.strip()
        return lines[0] if lines else "", hdrs, body[:400]
    except Exception as e:
        return f"ERR {e}", {}, b""


def rtsp_options(ip, port, timeout=3.0):
    try:
        s = socket.create_connection((ip, port), timeout=timeout)
        s.settimeout(timeout)
        req = (
            f"OPTIONS rtsp://{ip}:{port}/ RTSP/1.0\r\nCSeq: 1\r\n"
            "User-Agent: probe\r\n\r\n"
        ).encode()
        s.sendall(req)
        data = s.recv(1024)
        s.close()
        return data.decode("latin-1", "replace").strip()
    except Exception as e:
        return f"ERR {e}"


def onvif_discovery(local_ip, wait=3.0):
    """WS-Discovery multicast probe on 239.255.255.250:3702."""
    msg = (
        '<?xml version="1.0" encoding="UTF-8"?>'
        '<e:Envelope xmlns:e="http://www.w3.org/2003/05/soap-envelope" '
        'xmlns:w="http://schemas.xmlsoap.org/ws/2004/08/addressing" '
        'xmlns:d="http://schemas.xmlsoap.org/ws/2005/04/discovery" '
        'xmlns:dn="http://www.onvif.org/ver10/network/wsdl">'
        "<e:Header>"
        "<w:MessageID>uuid:11111111-2222-3333-4444-555555555555</w:MessageID>"
        "<w:To>urn:schemas-xmlsoap-org:ws:2005:04:discovery</w:To>"
        "<w:Action>http://schemas.xmlsoap.org/ws/2005/04/discovery/Probe</w:Action>"
        "</e:Header>"
        "<e:Body><d:Probe><d:Types>dn:NetworkVideoTransmitter</d:Types></d:Probe></e:Body>"
        "</e:Envelope>"
    ).encode()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
    try:
        s.bind((local_ip, 0))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                     socket.inet_aton(local_ip))
    except OSError as e:
        return [f"bind failed: {e}"]
    s.settimeout(wait)
    s.sendto(msg, ("239.255.255.250", 3702))
    hits = []
    t0 = time.time()
    while time.time() - t0 < wait:
        try:
            data, addr = s.recvfrom(65535)
        except socket.timeout:
            break
        text = data.decode("utf-8", "replace")
        import re
        xaddrs = re.findall(r"<[^>]*XAddrs[^>]*>(.*?)</", text)
        hits.append((addr[0], xaddrs))
    s.close()
    return hits


async def main():
    print(f"== full TCP sweep {TARGET} ==")
    ports = list(range(1, 10001)) + HIGH_PORTS
    ports = sorted(set(ports))
    sem = asyncio.Semaphore(400)

    async def one(p):
        async with sem:
            b = await probe(TARGET, p, timeout=0.9)
            return p, b

    t0 = time.time()
    results = await asyncio.gather(*(one(p) for p in ports))
    open_ports = [(p, b) for p, b in results if b is not None]
    print(f"scanned {len(ports)} ports in {time.time()-t0:.1f}s")
    print("open:", [p for p, _ in open_ports] or "none")

    print("\n== banners ==")
    for p, b in open_ports:
        show = b[:120] if b else b""
        print(f"  {p}: {show!r}")

    print("\n== HTTP probe ==")
    for p, _ in open_ports:
        status, hdrs, body = http_get(TARGET, p)
        if status.startswith("ERR"):
            print(f"  {p}: {status}")
            continue
        print(f"  {p}: {status}")
        for k in ("server", "www-authenticate", "content-type", "location"):
            if k in hdrs:
                print(f"      {k}: {hdrs[k]}")
        if body:
            snippet = body.decode("utf-8", "replace").replace("\r", " ").replace("\n", " ")
            print(f"      body: {snippet[:200]}")

    print("\n== RTSP OPTIONS ==")
    for p in (554, 8554, 10554):
        print(f"  {p}: {rtsp_options(TARGET, p)[:200]!r}")

    print("\n== ONVIF WS-Discovery (3s) ==")
    hits = onvif_discovery(LOCAL_IP)
    if not hits:
        print("  no reply")
    for ip, xaddrs in hits:
        print(f"  {ip}: {xaddrs}")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        sys.exit(1)
