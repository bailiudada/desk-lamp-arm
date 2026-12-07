import json
from dvrip import DVRIPCam

cam = DVRIPCam("192.168.1.10", user="admin", password="")
assert cam.login(), "登录失败"

# 1. 查看隐藏的 Wi-Fi 状态和扫描列表字段
for k in ["WIFIStatus", "WifiAPALL", "NetWork.WifiRoute", "NetWork.AP"]:
    try:
        print(f"\n--- {k} ---")
        print(json.dumps(cam.get_info(k), indent=2, ensure_ascii=False))
    except Exception as e:
        print(f"{k} 失败: {e}")

# 2. 控制变量测试：先保持 OPEN/NONE 不变，只改 SSID，看能不能写进去
wifi = cam.get_info("NetWork.Wifi")
wifi["SSID"] = "Test_Write_Check"
print("\n--- 测试只改 SSID (保持 OPEN) ---")
print("写入返回:", cam.set_info("NetWork.Wifi", wifi))
print("回读 SSID:", cam.get_info("NetWork.Wifi").get("SSID"))

# 3. 再测试带横杠的 "WPA2-PSK"
wifi["Auth"] = "WPA2-PSK"
wifi["EncrypType"] = "AES"
wifi["Keys"] = "12345678"
print("\n--- 测试 WPA2-PSK ---")
print("写入返回:", cam.set_info("NetWork.Wifi", wifi))
print("回读:", cam.get_info("NetWork.Wifi"))

cam.close()