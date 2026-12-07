# 摄像头工具（运维用，不参与运行时）

针对项目里那台 **雄迈 XM530_55X20-WG_8M**（固定 IP `192.168.1.10`）的一次性配置与排障脚本。
上位机运行时**不需要**这些脚本，`host/lamp_host/video/source.py` 直接拉 RTSP。

## 环境前提

- 摄像头用网线接 PC 的 USB 网卡，PC 该网卡配 `192.168.1.100 / 255.255.255.0`
- 摄像头**关闭了 ICMP**，`ping` 不通是正常的，用 `Test-NetConnection -Port` 判活
- 这台机器的无线驱动始终不加载（607 个运行时对象全缺、射频扫不到），**已放弃无线**

## 脚本

| 脚本 | 作用 |
|---|---|
| `camera_net.ps1` | 一键配网卡 + 扫网段 + 探端口。`-Restore` 还原网卡设置。纯 ASCII，PS 5.1 可直接跑 |
| `scan_camera.py` | 扫 `192.168.1.0/24` 找摄像头，报 IP/MAC/开放端口 |
| `probe_rtsp.py` | 用 OpenCV 打开 RTSP，打印分辨率/帧率/能读多少帧，验证取流 |
| `cam_read.py` | 读 ONVIF/私有接口的设备信息与当前编码配置 |
| `cam_fix.py` | 改帧率、码率、锐度、WDR 等（注意：锐度合法范围 **0–15**，编码配置 token 是 `000` 不是 `V_ENC_000`） |
| `cam_wifi.py` | 尝试写 `NetWork.Wifi` 配无线。**结论：写回 Ret:100 但回读不变，无线驱动没起，无效** |
| `sofia.py` | DVRIP/Sofia 私有协议封包（20 字节包头），供上面几个脚本复用 |
| `sofia_frame_test.py` | 专门试 Sofia 长度字段约定，抓原始回包确认包头到底几个字节 |
| `probe_xm_api.py` | 探雄迈 JSON CGI 接口，找 WiFi 配置端点（该固件对 GET 一律回 `Ret:136`） |
| `probe_xm_json.py` | 暴力试 JSON body 形状，再去找 WiFi 配置字段 |
| `probe_xm_json2.py` | 确认 JSON 接口的 action-key 约定，然后读网络配置 |

## 目录

| 子目录 | 内容 | 用途 |
|---|---|---|
| `web/` | `ui8899.html`、`cfg.js`、`m.jsp.txt` | 从摄像头 web 界面抓下来的前端资源，逆向 DVRIP 配置结构时对照用 |
| `logs/` | `camera_net.log`、`wifi_scan.txt`、`wifi_baseline.txt` | 配网与无线排查的现场记录（"无线驱动没起"这个结论的证据） |
| `samples/` | `frame_main.jpg`、`frame_sharp.jpg`、`frame_after.jpg` | 调锐度前后的画质对比样本 |

## 有用的地址

| 用途 | 地址 |
|---|---|
| RTSP 主码流 | `rtsp://192.168.1.10:554/user=admin&password=&channel=1&stream=0.sdp?` |
| RTSP 子码流 | 同上，`stream=1.sdp?` |
| ONVIF | `http://192.168.1.10:8899/onvif/device_service` |
| 私有协议 | TCP 34567 |

主码流已调到 1920×1080@25fps 给面板，子码流 640×360 给视觉。

## 踩过的坑

- **DVRIP 包头是 20 字节**，不是 8 字节：`struct.pack("BB2xII2xHI", 255, ver, session, count, msg, len+2)`。按 8 字节算会一直失败。
- ONVIF 写 WiFi 一律 `Action Not Implemented`；DVRIP 写 `NetWork.Wifi` 返回成功但实际不生效。
- 锐度写 55 被拒——范围是 0–15。
- OSD 水印关不掉，该型号没有对应 ONVIF 接口。
