"""Dump everything the camera says about its network/wifi capabilities."""
import json

from dvrip import DVRIPCam

cam = DVRIPCam("192.168.1.10", user="admin", password="")
assert cam.login(), "登录失败"

print("=== SystemInfo ===")
try:
    print(json.dumps(cam.get_system_info(), indent=2, ensure_ascii=False))
except Exception as e:
    print("失败:", e)

print("\n=== SystemFunction (能力集) ===")
try:
    caps = cam.get_system_capabilities()
    print(json.dumps(caps, indent=2, ensure_ascii=False)[:3000])
except Exception as e:
    print("失败:", e)

print("\n=== 逐个尝试 WiFi 相关配置项 ===")
for name in ["NetWork.Wifi", "NetWork.WifiMode", "NetWork.WifiRoute", "NetWork.AP",
             "WifiAPALL", "WIFIStatus", "NetWork.NetDHCP", "NetWork.NetCommon",
             "NetWork.WifiScan"]:
    try:
        v = cam.get_info(name)
        if isinstance(v, dict) and v.get("Ret") not in (None, 100):
            print(f"  {name:<22} Ret={v.get('Ret')} (不存在/不支持)")
        else:
            print(f"  {name:<22} OK -> {json.dumps(v, ensure_ascii=False)[:220]}")
    except Exception as e:
        print(f"  {name:<22} 异常: {e}")

cam.close()
