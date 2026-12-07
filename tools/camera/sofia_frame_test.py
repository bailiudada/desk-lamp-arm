"""Figure out the Sofia framing on 34567 by trying length conventions and watching raw replies."""
import socket
import struct

HOST = "192.168.1.10"
PORT = 34567


def attempt(name, header, payload, timeout=8.0):
    sock = socket.create_connection((HOST, PORT), timeout=timeout)
    sock.settimeout(timeout)
    try:
        sock.sendall(header + payload)
        chunks = []
        try:
            while True:
                c = sock.recv(4096)
                if not c:
                    break
                chunks.append(c)
                if sum(len(x) for x in chunks) > 8192:
                    break
        except socket.timeout:
            pass
        data = b"".join(chunks)
        print(f"  {name:<34} sent={len(header)+len(payload)}B  recv={len(data)}B  {data[:80]!r}")
        return data
    finally:
        sock.close()


login = ('<?xml version="1.0" encoding="UTF-8"?><body><LoginUser version="1.0.0">'
         "<UserName>admin</UserName><Password></Password></LoginUser></body>").encode()
devinfo = ('<?xml version="1.0" encoding="UTF-8"?><body><GetDeviceInfo version="1.0.0">'
           "</GetDeviceInfo></body>").encode()

print("== framing experiments on 34567 ==")
# A: 4-byte magic + LE payload length
attempt("magic + len(payload)", b"\xff\x00\x00\x00" + struct.pack("<I", len(login)), login)
# B: 4-byte magic + LE total length (payload + 8)
attempt("magic + len(total)", b"\xff\x00\x00\x00" + struct.pack("<I", len(login) + 8), login)
# C: 8-byte magic (XM 'new' style) + LE payload length
attempt("8B magic + len(payload)", b"\xff" * 8 + struct.pack("<I", len(login)), login)
# D: bare XML, no framing
attempt("bare XML", b"", login)
# E: device info without login
attempt("devinfo, magic+len(payload)", b"\xff\x00\x00\x00" + struct.pack("<I", len(devinfo)), devinfo)
# F: header only, no payload
attempt("header only len=0", b"\xff\x00\x00\x00" + struct.pack("<I", 0), b"")
