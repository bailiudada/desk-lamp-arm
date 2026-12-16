# 机械臂 3D 调试器

给桌面系 D / 固件系 W 做**运动前的可达性预览**和**运动中的状态可视化**。不是物理仿真，不模拟重力碰撞——目标是回答三个问题：

1. 我想去的点，固件逆解能不能到？
2. 请求 pitch 和实际 pitch 差多少？
3. 机械臂现在到底在哪（关节角 + 固件正解出来的位姿）？

## 运行

```bash
# 进 host/ 目录，装可选依赖（CI 不装，只有用查看器时才需要）
pip install fastapi uvicorn pyserial

# 连真机：只绑 127.0.0.1，自动打开浏览器（默认只读）
python -m tools.arm_viewer --port COM10

# 允许页面把粉色预览姿态真的下发给机械臂（显式开关，默认关闭）
python -m tools.arm_viewer --port COM10 --allow-motion

# 没接设备：用 2026-12-14 的实机回读值演示
python -m tools.arm_viewer --no-serial

# 不自动开浏览器 / 换端口
python -m tools.arm_viewer --port COM10 --no-open --web-port 8766
```

## 两个模型：拖一个，让另一个跟过去

页面里有**两套连杆**：蓝色是串口实时回读的**实际姿态**（逐帧插值，运动是连续动画），
粉色是**目标姿态预览**（可拖拽）。拖粉色连杆末端的**黄色球**：

- 默认沿「面向相机的平面」拖动；按住 `Shift` 只在桌面水平面拖动
- 拖动时实时跑逆解、更新粉色连杆、回写左侧 `x/y/z`，越界会被夹到 `safety.pose_bounds`
- 不可达时黄色球变红、显示 `OUT_OF_REACH` / 限位状态，「生成并下发」按钮禁用
- 拖空白处是旋转视角，滚轮缩放；「对齐到实际姿态」把粉色模型拉回蓝色当前位置

拖好后点「生成并下发」：

- `--allow-motion` 模式：`POST /api/move` 收**桌面系 D** 目标，服务端减 `h` 转 W 后下发
  `pose x y z pitch`（**不写时长**，固件按 vmax/amax 自动规划梯形曲线，起停平滑），
  蓝色模型随 10Hz 回读动起来，`EVT arm.arrived` 显示实际到达值
- 默认只读模式：只把命令打印在输出区，并提示需要 `--allow-motion`，**一个字节都不会写到串口**

`pitch` 仍用输入框给（固件 `pose` 只接受 −90~0°，请求值可能被退让，页面显示实际 pitch）。

## 灯罩俯仰 / 腕舵机 ID3（单轴调试）

面板的「灯罩俯仰 / 腕舵机 ID3」折叠区用于单独调末端灯头的俯仰：

- 两套模型的末端都画了**灯罩**（台体，细端接腕轴、锥口朝出光口，占腕轴→出光口末段一半长度，约 8.9cm），随光轴 `a=肩+肘+腕` 实时俯仰
- 拖「腕角」滑块 → 只改**粉色预览**的 wrist、灯罩跟着转；「下发腕俯仰」才动真机
- 下发走 `POST /api/joint`：后端先 poll 当前四关节，**只替换 wrist**、其余三轴原样保留，
  发一条 `joint B S E W`——避免把其它轴清零。同样受 `--allow-motion` 约束

固件五路舵机：底座 6 / 肩 5 / 肘 4 / **腕俯仰 3** / 腕自转 2（1 号夹爪已拆）。
"第 4 个关节 B/S/E/W 的 W" 和 "ID3" 是同一个腕俯仰轴，直接决定灯罩高低。

## 安全限位（固定只读）

安全限位是固定值，面板只展示不可改，后端也无写入接口：

| 轴 | 固定范围（桌面系 D） | 说明 |
|---|---|---|
| x | 0 ~ 37 cm | 底座 ±90° ⇒ x≥0；水平伸展最大 L2+L3+L4 = 37.03 |
| y | ±37 cm | 同上，base 转到 ±90° |
| z | 10 ~ 34.2 cm | 下限 10 为人为桌面保护；上限 h+L1+L2+L3 = 34.22 |
| pitch | -77.3 ~ 0 ° | z≥10 时再往下俯仰够不到，IK 必无解；上限 0 为固件 pose 域 |

关节硬限位固定取固件 `withinLimits`：base ±90 / shoulder 0–180 / elbow ±90 / wrist ±90。
`/api/limits` 只读；`safety.pose_bounds` 配置只能比上表更紧（取交集），不能放宽。
越界的 `pose` / `joint` 在**下发前**就被拒，串口一个字节不发。

## 设计约束（改代码前必读）

### 1. 运动学只能有一份权威实现

`kinematics.py` 是 `esp32/lib/core/Kinematics.cpp` 的**镜像**，不是独立实现。
`host/tests/test_arm_viewer.py` 里的黄金用例直接抄自 `esp32/test/test_core/test_main.cpp`：
四组 FK(IK(p)) 往返、超远、过近、NaN、L4 非法值。

**固件改了运动学而这里没改 → 测试必须红。** 不许"工具说可达、固件说 OutOfReach"。

浏览器要即时画目标姿态，所以 `static/index.html` 里还有一份 JS 版逆解**和一份 FK**，
它们同样必须与 `kinematics.py` 逐行一致：关节角一律用「度」，`atan2` 的结果**只能乘一次 `R2D`**；
FK 从肩关节起每一项都要叠 `L1=2.89`（漏了它，连杆末端会比目标球低 2.89cm）。
2026-12-14 本地调试抓到过前端把 base 角连乘两次、导致 `y≠0` 目标画错的 bug，
以及 FK 漏 `L1` 的偏差；修好后用 10 组离线点位对照过 JS 逆解、7 组关节角对照过 JS FK
与 Python 镜像，再用 4 组实机点位对照过 Python 镜像与固件回执，
关节角、位姿、可达状态、退让后的实际 pitch 三者一致。

如果以后要彻底消除双实现，优先给固件加 `ik X Y Z P` 查询命令，让工具直接问固件，而不是再维护一份 Python 代码。

### 2. 默认只读，运动必须显式开启

`bridge.poll()` 唯一的写操作是 `get\n`（见 `test_bridge_never_sends_motion`）。
`EVT arm.arrived` 只被动接收。默认开着查看器不会让机械臂动。

运动写入口有两个：`bridge.move_to()`（`pose`）和 `bridge.move_joint()`（单关节 `joint`），
都只在 `--allow-motion` 下注册对应路由（`/api/move`、`/api/joint`）；`move_joint`
会先 poll 当前姿态补齐另外三轴，避免单轴调试把别的关节清零。`/api/limits` 只读。

两条运动路由都在下发前做越界检查（坐标边界在**桌面系**、关节角用固件硬限位），
坐标再走 `lamp_host.world.to_firmware_z` 换算。不注册路由 = 页面上点按钮也没有通道；
没有第三处能写串口。`test_move_route_absent_by_default`、
`test_move_to_is_explicit_and_uses_desk_frame`、`test_move_joint_only_changes_wrist`
把这几条约定锁住。

### 3. 坐标口径

- 对外 **D 系**：原点在底座轴线与桌面交点，`z=0` 是桌面，`x` 前 / `y` 左 / `z` 上，cm
- 固件 **W 系**：`z_W = z_D - h`，`h = world.desk_height_cm`（当前手测 12.0 ±0.5）
- `pose` 命令只接受 `pitch ∈ [-90°, 0°]`；请求 -30 实际可能得到 -49，必须读 `achieved_pitch`

### 4. 精度前提

当前 `L4=17.70cm` 仍是厂家夹爪值，灯罩装好后未重标；`h` 是手测值。
所以本工具验证的是"**数学上能不能到**"，不是"出光口真的落在那一点"。绝对精度要等 L4 重测 + 九点标定。

## 文件

| 文件 | 作用 |
|---|---|
| `kinematics.py` | C++ 运动学的 Python 镜像：FK / IK / 俯仰退让 / 限位 |
| `bridge.py` | 解析 `get` 回执与 `EVT arm.arrived`；无串口时给演示姿态；显式 `move_to` / `move_joint` 下发；固定安全限位常量 |
| `server.py` | FastAPI + WebSocket，只绑 `127.0.0.1`；`/api/config`、`/api/limits`（只读）、可选 `/api/move` 与 `/api/joint` |
| `static/index.html` | three.js 预览：可拖拽的目标模型 + 实时动画模型（含灯罩）、D/W 双坐标系、限位框只读展示、腕俯仰单轴调试 |
| `tests/test_arm_viewer.py` | 黄金用例 + 桥解析测试（在 `host/tests/` 下） |

## 依赖策略

CI 的 `host` job **不安装** fastapi / uvicorn / three.js 运行时；这些是查看器的可选依赖，
只有真正启动 `--port` 模式才需要。`server.py` 把 FastAPI 导入放在函数内，
所以 CI 只跑单测时不会因为它缺依赖而红。three.js 走 CDN，断网时页面会提示，
不影响仓库里的 Python 测试。
