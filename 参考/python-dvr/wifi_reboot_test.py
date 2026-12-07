"""写 WiFi -> 重启 -> 等待 -> 回读，验证写入是否需要重启才生效。"""
import json
import os
import time

from dvrip import DVRIPCam

IP = "192.168.1.10"
SSID = "玖号公寓"
# WiFi 密码不写进仓库：export LAMP_WIFI_PASS=xxx 后再跑
PWD = os.environ.get("LAMP_WIFI_PASS", "")


def connect(timeout=8, retries=12, gap=5):
    for i in range(retries):
        try:
            cam = DVRIPCam(IP, user="admin", password="")
            cam.connect(timeout=timeout)
            if cam.login():
                return cam
            cam.close()
        except Exception as e:
            print(f"  第{i+1}次连接失败: {e}")
        time.sleep(gap)
    return None


cam = connect()
assert cam, "无法连接摄像头"

before = cam.get_info("NetWork.Wifi")
print("写前 SSID:", before.get("SSID"), "| Auth:", before.get("Auth"))

cfg = dict(before)
cfg.update({
    "Enable": True,
    "SSID": SSID,
    "Keys": PWD,
    "KeyType": 0,
    "NetType": "Infra",
    "Auth": "WPA2PSK",
    "EncrypType": "AES",
    "Channel": 0,
})
print("写入响应:", cam.set_info("NetWork.Wifi", cfg))
print("写后立即回读 SSID:", cam.get_info("NetWork.Wifi").get("SSID"))

print("\n重启中...")
try:
    cam.reboot(wait=20)
except Exception as e:
    print("  重启指令异常（正常）:", e)

print("等待设备回来...")
time.sleep(25)
cam = connect()
if not cam:
    print("重连失败：设备可能已切到 WiFi 并换了 IP")
    raise SystemExit(1)

after = cam.get_info("NetWork.Wifi")
print("\n重启后回读:")
print(json.dumps(after, indent=2, ensure_ascii=False))
print("\n判定:", "生效" if after.get("SSID") == SSID else "仍未生效")

try:
    print("\nWIFIStatus:", json.dumps(cam.get_info("WIFIStatus"), ensure_ascii=False))
except Exception as e:
    print("WIFIStatus 读取失败:", e)

cam.close()
