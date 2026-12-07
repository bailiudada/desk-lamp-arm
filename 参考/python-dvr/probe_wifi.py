import json
from dvrip import DVRIPCam

IP = "192.168.1.10"
USER = "admin"
# 常见默认密码：空字符串 ""，如果登录失败可依次改为 "admin" 或 "123456"
PASSWORD = ""

cam = DVRIPCam(IP, user=USER, password=PASSWORD)
if not cam.login():
    raise RuntimeError("登录失败！请检查 IP 是否可达，或尝试修改 PASSWORD。")

print("=== 登录成功 ===")

# 依次读取网络、Wi-Fi、DHCP 和设备能力集
for path in ["NetWork.Wifi", "NetWork.NetDHCP", "NetWork.NetCommon", "NetWork.WifiMode"]:
    print(f"\n--- {path} ---")
    try:
        data = cam.get_info(path)
        print(json.dumps(data, indent=2, ensure_ascii=False))
    except Exception as e:
        print(f"读取失败或不支持该字段: {e}")

print("\n--- NetServerFunction (能力集) ---")
try:
    caps = cam.get_system_capabilities()
    print(json.dumps(caps.get("NetServerFunction", caps), indent=2, ensure_ascii=False))
except Exception as e:
    print(f"读取能力集失败: {e}")

cam.close()