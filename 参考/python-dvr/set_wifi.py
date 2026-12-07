import json
from dvrip import DVRIPCam

# ====== 只需修改这里 ======
WIFI_SSID = "白柳的iPhone"   # ⚠️ 必须是 2.4GHz 频段！
WIFI_PASS = "bailiuliu"
# 如果你的路由器是比较老的 WPA 加密可改 "WPAPSK"；无密码热点则改 "OPEN" 和 "NONE"
WIFI_AUTH = "WPA2PSK"             # 现代路由器/手机热点绝大多数是 WPA2PSK
WIFI_ENCRYP = "AES"               # 对应加密算法 AES
# ==========================

cam = DVRIPCam("192.168.1.10", user="admin", password="")
assert cam.login(), "登录失败！请确认电脑当前仍连着摄像头的热点"

# 1. 读取当前配置
wifi = cam.get_info("NetWork.Wifi")

# 2. 按雄迈标准字段修改 (get -> mutate -> set)
wifi["Enable"] = True
wifi["SSID"] = WIFI_SSID
wifi["Keys"] = WIFI_PASS
wifi["KeyType"] = 0               # 雄迈协议固定为 0
wifi["NetType"] = "Infra"         # 连接路由器模式（Station）
wifi["Auth"] = WIFI_AUTH
wifi["EncrypType"] = WIFI_ENCRYP

# 3. 写入配置并检查返回结果
res = cam.set_info("NetWork.Wifi", wifi)
print("写入响应:", res)

# 4. 回读确认是否已真正写入内存/Flash
check = cam.get_info("NetWork.Wifi")
print("回读当前 WiFi 配置:", json.dumps(check, indent=2, ensure_ascii=False))

# 5. 重启使配置生效（该库内置 reboot 会自动保持连接 ~15 秒确保摄像头执行重启）
print("正在重启摄像头，请等待约 15~30 秒...")
try:
    cam.reboot()
except Exception as e:
    print("重启指令已发送（连接断开属正常现象）:", e)