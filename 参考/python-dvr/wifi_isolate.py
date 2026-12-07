"""按"每次启动只处理第一次 NetWork.Wifi 写入"的规律，逐项隔离测试。

每个变体独立占用一次启动：
    软重启 -> 连接 -> 读基准 -> 写 -> 软重启 -> 连接 -> 回读 -> 判定

变体顺序按风险从低到高：先只改加密字段（SSID 不动，不会触发重连），
再改 SSID，最后一起改。
"""
import json
import os
import sys
import time

from dvrip import DVRIPCam

IP = "192.168.1.10"
SSID_CN = "玖号公寓"
# WiFi 密码不写进仓库：export LAMP_WIFI_PASS=xxx 后再跑
PWD = os.environ.get("LAMP_WIFI_PASS", "")

VARIANTS = [
    # 只改加密字段，SSID 保持不动 —— 没有任何断连风险
    ("仅加密字段", {"Auth": "WPA2PSK", "EncrypType": "AES", "Keys": PWD}),
    # 只改中文 SSID，加密保持 OPEN
    ("仅中文SSID", {"SSID": SSID_CN}),
    # 目标配置
    ("中文SSID+加密", {"SSID": SSID_CN, "Auth": "WPA2PSK", "EncrypType": "AES", "Keys": PWD}),
]


def connect(retries=18, gap=5):
    for _ in range(retries):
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


def reboot_and_wait(cam=None):
    if cam is not None:
        try:
            cam.reboot(wait=10)
        except Exception:
            pass
        try:
            cam.close()
        except Exception:
            pass
    time.sleep(28)
    return connect()


def brief(cfg):
    return {k: cfg.get(k) for k in ("SSID", "Auth", "EncrypType", "Keys", "Channel", "NetType")}


cam = connect()
if not cam:
    raise SystemExit("起始连接失败")

results = []
for name, changes in VARIANTS:
    print(f"\n{'='*54}\n[{name}]  {json.dumps(changes, ensure_ascii=False)}")

    # 先开一个干净的启动窗口
    cam = reboot_and_wait(cam)
    if not cam:
        print("  重启后连不上，跳过")
        continue

    base = cam.get_info("NetWork.Wifi")
    print("  写入前:", json.dumps(brief(base), ensure_ascii=False))

    cfg = dict(base)
    cfg.update(changes)
    r = cam.set_info("NetWork.Wifi", cfg)
    print("  响应 Ret:", r.get("Ret"))

    # 再重启一次，让 flash 生效
    cam = reboot_and_wait(cam)
    if not cam:
        print("  !!! 重启后连不上（可能已切到 WiFi 换了 IP）")
        results.append((name, "LOST"))
        break

    after = cam.get_info("NetWork.Wifi")
    print("  重启后:", json.dumps(brief(after), ensure_ascii=False))

    landed = all(str(after.get(k)) == str(v) for k, v in changes.items())
    print("  判定:", "✅ 落地" if landed else "❌ 被丢弃")
    results.append((name, "OK" if landed else "DROP"))

print("\n" + "=" * 54)
for n, s in results:
    print(f"  {n:14s} {s}")
cam.close()
