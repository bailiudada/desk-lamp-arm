"""把摄像头 WiFi 写到 玖号公寓（2.4GHz, WPA2PSK/AES）。

写入成功只代表进了内存/Flash，必须 reboot 才生效，reboot 后原 IP 可能变。
先用 python set_wifi_9hao.py 写 + 回读，再 python set_wifi_9hao.py --reboot 重启。
"""
import json
import os
import sys

from dvrip import DVRIPCam

IP = "192.168.1.10"
SSID = "玖号公寓"
# WiFi 密码不写进仓库：export LAMP_WIFI_PASS=xxx 后再跑
PASSWORD = os.environ.get("LAMP_WIFI_PASS", "")

cam = DVRIPCam(IP, user="admin", password="")
if not cam.login():
    raise SystemExit("登录失败")

print("=== 写入前 ===")
before = cam.get_info("NetWork.Wifi")
print(json.dumps(before, indent=2, ensure_ascii=False))

wifi = dict(before)
wifi["Enable"] = True
wifi["SSID"] = SSID
wifi["Keys"] = PASSWORD
wifi["KeyType"] = 0          # 雄迈固定 0
wifi["NetType"] = "Infra"    # 连路由器（Station）
wifi["Auth"] = "WPA2PSK"     # 注意：无横杠，写成 WPA2-PSK 会被拒
wifi["EncrypType"] = "AES"
wifi["Channel"] = 0          # 0 = 自动跟随 AP

print("\n=== 写入 ===")
res = cam.set_info("NetWork.Wifi", wifi)
print("响应:", res)

print("\n=== 回读 ===")
after = cam.get_info("NetWork.Wifi")
print(json.dumps(after, indent=2, ensure_ascii=False))

ok = (
    after.get("SSID") == SSID
    and after.get("Auth") == "WPA2PSK"
    and after.get("EncrypType") == "AES"
)
print("\n判定:", "写入成功" if ok else "写入未生效，检查 Auth/EncrypType 拼写")

# WiFi 状态（连接情况）
for key in ("WIFIStatus",):
    try:
        print(f"\n--- {key} ---")
        print(json.dumps(cam.get_info(key), indent=2, ensure_ascii=False))
    except Exception as e:
        print(f"{key} 读取失败: {e}")

if "--reboot" in sys.argv and ok:
    print("\n正在重启，等待设备断开...")
    try:
        cam.reboot()
    except Exception as e:
        print("重启指令已发出（连接断开属正常）:", e)
else:
    cam.close()
