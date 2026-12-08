#!/usr/bin/env python
# -*- coding: UTF-8 -*-
import os
import sys
from dvrip import DVRIPCam
import json

# 摄像头凭据一律走环境变量，不要写进仓库（这里是公开仓库）。
#   DVR_HOST=192.168.1.10 DVR_USER=admin DVR_PASSWORD=xxx python connect.py
# 本项目的 XM530 走有线，settings.yaml 里密码为空；是否设密码以设备实际为准。
host_ip = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("DVR_HOST", "192.168.1.10")
user = os.environ.get("DVR_USER", "admin")
password = os.environ.get("DVR_PASSWORD", "")

cam = DVRIPCam(host_ip, user=user, password=password)

if cam.login():
    print("Success! Connected to " + host_ip)
else:
    print("Failure. Could not connect.")

info = cam.get_info("fVideo.OSDInfo")
print(json.dumps(info, ensure_ascii=False))
info["OSDInfo"][0]["Info"] = [u"Тест00", "Test01", "Test02"]
# info["OSDInfo"][0]["Info"][1] = ""
# info["OSDInfo"][0]["Info"][2] = ""
# info["OSDInfo"][0]["Info"][3] = "Test3"
info["OSDInfo"][0]["OSDInfoWidget"]["EncodeBlend"] = True
info["OSDInfo"][0]["OSDInfoWidget"]["PreviewBlend"] = True
# info["OSDInfo"][0]["OSDInfoWidget"]["RelativePos"] = [6144,6144,8192,8192]
cam.set_info("fVideo.OSDInfo", info)
# enc_info = cam.get_info("Simplify.Encode")
# Motion detection: turn it on and route events into recording.
# cam.set_detect_info({
#     "MotionDetect":   [{"Enable": True,
#                         "EventHandler": {"RecordEnable": True},
#                         "Level": 5}],
#     "HumanDetection": [{"Enable": False}],
# })
# Alarm example
def alarm(content, ids):
    print(content)


cam.setAlarm(alarm)
cam.alarmStart()
# cam.get_encode_info()
# sleep(1)
# cam.get_camera_info()
# sleep(1)

# enc_info[0]['ExtraFormat']['Video']['FPS'] = 20
# cam.set_info("Simplify.Encode", enc_info)
# sleep(2)
# print(cam.get_info("Simplify.Encode"))
# cam.close()
