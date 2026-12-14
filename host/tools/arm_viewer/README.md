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
  `pose x y z pitch 1500`，蓝色模型随 10Hz 回读动起来，`EVT arm.arrived` 显示实际到达值
- 默认只读模式：只把命令打印在输出区，并提示需要 `--allow-motion`，**一个字节都不会写到串口**

`pitch` 仍用输入框给（固件 `pose` 只接受 −90~0°，请求值可能被退让，页面显示实际 pitch）。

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

唯一的例外是 `bridge.move_to()`：只有 `--allow-motion` 时 `server.py` 才注册 `/api/move`，
且先按 `safety.pose_bounds` 在**桌面系**做越界检查，再走 `lamp_host.world.to_firmware_z`
换算后下发一条 `pose`。不注册路由 = 页面上点按钮也没有通道；没有第二处能写串口。
`test_move_route_absent_by_default` 和 `test_move_to_is_explicit_and_uses_desk_frame`
把这两条约定锁住。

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
| `bridge.py` | 解析 `get` 回执与 `EVT arm.arrived`；无串口时给演示姿态；显式 `move_to` 下发 |
| `server.py` | FastAPI + WebSocket，只绑 `127.0.0.1`；`/api/config`、可选 `/api/move` |
| `static/index.html` | three.js 预览：可拖拽的目标模型 + 实时动画模型、D/W 双坐标系、限位框 |
| `tests/test_arm_viewer.py` | 黄金用例 + 桥解析测试（在 `host/tests/` 下） |

## 依赖策略

CI 的 `host` job **不安装** fastapi / uvicorn / three.js 运行时；这些是查看器的可选依赖，
只有真正启动 `--port` 模式才需要。`server.py` 把 FastAPI 导入放在函数内，
所以 CI 只跑单测时不会因为它缺依赖而红。three.js 走 CDN，断网时页面会提示，
不影响仓库里的 Python 测试。
