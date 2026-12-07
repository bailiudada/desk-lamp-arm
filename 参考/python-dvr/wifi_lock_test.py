"""重启后连续多次写入，判断是"每次启动只接受一次"还是"字段格式导致整包被拒"。"""
import json
import time

from dvrip import DVRIPCam

IP = "192.168.1.10"


def connect(retries=12, gap=5):
    for i in range(retries):
        try:
            cam = DVRIPCam(IP, user="admin", password="")
            cam.connect(timeout=8)
            if cam.login():
                return cam
            cam.close()
        except Exception:
            pass
        time.sleep(gap)
    return None


cam = connect()
assert cam, "连不上"

print("重启前 SSID:", cam.get_info("NetWork.Wifi").get("SSID"))
print("重启...")
try:
    cam.reboot(wait=20)
except Exception:
    pass
time.sleep(25)

cam = connect()
assert cam, "重启后连不上"

print("\n重启后基准:", json.dumps(cam.get_info("NetWork.Wifi"), ensure_ascii=False))

# 连写三次，每次不同值，每次立刻回读
for i, ssid in enumerate(["AAA111", "BBB222", "CCC333"], 1):
    cfg = dict(cam.get_info("NetWork.Wifi"))
    cfg["SSID"] = ssid
    r = cam.set_info("NetWork.Wifi", cfg)
    back = cam.get_info("NetWork.Wifi")
    print(f"  第{i}次 写 {ssid}: Ret={r.get('Ret')} -> 回读 {back.get('SSID')!r}")

# 再试一次：把 IP 字段改成整数
cfg = dict(cam.get_info("NetWork.Wifi"))
cfg["SSID"] = "DDD444"
cfg["HostIP"] = 0x010AA8C0
cfg["GateWay"] = 0x0101A8C0
cfg["Submask"] = 0x00FFFFFF
r = cam.set_info("NetWork.Wifi", cfg)
print(f"  IP用整数 写 DDD444: Ret={r.get('Ret')} -> 回读 {cam.get_info('NetWork.Wifi').get('SSID')!r}")

# 试 Name 之外的写法：直接 send 1040
data = cam.send(1040, {"Name": "NetWork.Wifi", "SessionID": "0x%08X" % cam.session,
                       "NetWork.Wifi": {"SSID": "EEE555"}})
print(f"  最小载荷 写 EEE555: Ret={data.get('Ret')} -> 回读 {cam.get_info('NetWork.Wifi').get('SSID')!r}")

cam.close()
