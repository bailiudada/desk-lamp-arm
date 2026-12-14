"""机械臂调试查看器：运动学镜像 + 串口状态桥 + 本地 Web 展示。

入口：``python -m tools.arm_viewer --port COM10``
纯离线使用：``python -m tools.arm_viewer --no-serial``
"""
from .kinematics import JointAngles, WorldPose, forward, inverse, inverse_nearest_pitch

__all__ = ["JointAngles", "WorldPose", "forward", "inverse", "inverse_nearest_pitch"]
