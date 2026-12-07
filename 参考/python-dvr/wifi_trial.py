"""控制变量测试：定位 NetWork.Wifi 写入被静默丢弃的原因。

每步只改一个变量，写完立刻回读，看哪一步开始不生效。
"""
import json
import os

from dvrip import DVRIPCam

# WiFi 密码不写进仓库：export LAMP_WIFI_PASS=xxx 后再跑
PWD = os.environ.get("LAMP_WIFI_PASS", "")

cam = DVRIPCam("192.168.1.10", user="admin", password="")
assert cam.login(), "登录失败"

base = cam.get_info("NetWork.Wifi")
print("基准:", json.dumps({k: base[k] for k in ("SSID", "Auth", "EncrypType", "Channel")},
                         ensure_ascii=False))


def trial(name, **changes):
    cfg = dict(base)
    cfg.update(changes)
    cam.set_info("NetWork.Wifi", cfg)
    got = cam.get_info("NetWork.Wifi")
    applied = all(got.get(k) == v for k, v in changes.items())
    print(f"\n[{name}]")
    print(f"  送: {changes}")
    print(f"  回: SSID={got.get('SSID')!r} Auth={got.get('Auth')!r} "
          f"EncrypType={got.get('EncrypType')!r} Channel={got.get('Channel')}")
    print(f"  -> {'生效' if applied else '未生效'}")
    return got


# 1) 只改 ASCII SSID
trial("只改ASCII SSID", SSID="JHGY_TEST")

# 2) 只改加密方式（SSID 保持上一步的 ASCII）
base = cam.get_info("NetWork.Wifi")
trial("只改Auth=WPA2PSK", Auth="WPA2PSK", EncrypType="AES", Keys=PWD)

# 3) 中文 SSID（加密保持上一步）
base = cam.get_info("NetWork.Wifi")
trial("中文SSID", SSID="玖号公寓")

# 4) 中文 SSID + 指定信道
base = cam.get_info("NetWork.Wifi")
trial("中文SSID+Channel1", SSID="玖号公寓", Channel=1)

# 5) 关掉再开
base = cam.get_info("NetWork.Wifi")
cfg = dict(base)
cfg["Enable"] = False
cam.set_info("NetWork.Wifi", cfg)
cfg = cam.get_info("NetWork.Wifi")
cfg.update({"Enable": True, "SSID": "玖号公寓", "Auth": "WPA2PSK",
            "EncrypType": "AES", "Keys": PWD})
cam.set_info("NetWork.Wifi", cfg)
got = cam.get_info("NetWork.Wifi")
print(f"\n[先禁用再启用]\n  回: {json.dumps({k: got.get(k) for k in ('SSID','Auth','EncrypType','Enable')}, ensure_ascii=False)}")

cam.close()
