# vision_node_cpp · ROBOMINI 2027 机甲杯自瞄视觉算法

华南大猫队 · 2027 机甲杯中期考核提交

| 仓库 | 地址 |
|---|---|
| 视觉算法（本仓库） | https://github.com/AustinFengbx/vision_node_cpp |
| 仿真平台 | https://github.com/AustinFengbx/robomini_sim |

---

## 一、功能

面向能量机关（五靶）的自瞄算法，作为 ROS 2 节点运行：

1. **灯效识别**：区分“待激活”（4 条灯条全亮）与“已激活”（两侧 2 条亮），并在图像中标注
2. **相机接入**：订阅 `/camera/image_raw`，内参自动从 `/camera/camera_info` 读取
3. **位姿解算**：四灯条 PnP + 灯条半径反推深度兜底，输出枪管所需转角
4. **闭环击打**：四阶段（固定靶 / 随机固定靶 / 小机关 / 大机关）连续命中

## 二、环境

| 项 | 版本 |
|---|---|
| Ubuntu | 24.04 |
| ROS 2 | Jazzy |
| Gazebo | Harmonic（gz-sim 8.15） |
| OpenCV | 4.6 |
| 编译 | CMake ≥ 3.16、GCC 13、C++17 |

## 三、构建

```bash
# 先编译仿真工作空间（提供 robomini_interfaces）
cd ~/robomini_sim && scripts/build.sh

# 再编译本包
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
colcon build --packages-select vision_node_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 四、运行

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
source ~/ros2_ws/install/setup.bash

# 起仿真
~/robomini_sim/run_sim.sh gui

# 起算法（mode: 0=仅识别 1=只瞄 2=瞄+开火）
ros2 run vision_node_cpp vision_node_cpp --ros-args \
  -p use_sim_time:=true -p mode:=2 -p fire_enable:=true
```

查看识别标注：

```bash
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

## 五、目录结构

```
├── include/vision_node_cpp/
│   ├── detector.hpp              算法与 ROS 的接口
│   └── legacy/                   算法原始头文件（参数、检测、位姿）
├── src/
│   ├── vision_node.cpp           ROS 管线、闭环控制、开火门控
│   ├── detector.cpp              适配层、丢帧外推
│   ├── snap.cpp                  截图工具
│   └── legacy/                   灯条检测、位姿解算、参数表、离线自检
├── config/config.yaml            算法参数表
├── docs/                         技术文档与配图
└── launch/vision.launch.py
```

## 六、实测结果

| 阶段 | 有效命中 | 说明 |
|---|---|---|
| 固定靶 | 5 | 每发 30 分 |
| 随机固定靶 | 5 | 每发 40 分 |
| 小能量机关 | 5+ | 每发 50 分，60°/s |
| 大能量机关 | 5+ | 每发 60 分，峰值 120°/s |

120 秒连续验证：四个阶段全部完成，**有效命中 45/50 发 ≈ 90%**；同配置另一轮为 61/68 发 ≈ 89.7%；整段 found=96.9%（含换靶空帧，有靶帧 100%）。单发模式下每个有效命中平均消耗约 1.1 发球。

命中率的关键设置：
- `single_shot=true`：每次只发一发，0.9 s 冷却并重新累计稳定帧后再发；
- `aim_tolerance_deg=1.5`：只有瞄准残差连续 5 帧小于 1.5° 才允许开火；
- `aim.muzzle_y_m=0.075`、`aim.muzzle_z_m=0.059`：补偿相机/枪口位置差；
- 动靶提前量在节点中用低通后的云台角速度乘 (飞行时间 + 伺服滞后时间) 计算；
- 运行前必须清干净旧进程：残留的 `parameter_bridge`/`gz sim` 会把帧率拖到 20 fps 以下，导致命中率大幅下降。

## 七、文档

| 文件 | 内容 |
|---|---|
| `docs/ROBOMINI算法考核技术文档.docx` | 考核技术文档（Word） |
| `docs/ROBOMINI算法考核技术文档.pdf` | 考核技术文档（PDF） |
| `docs/技术文档.md` | 技术文档 Markdown 源 |
| `docs/images/` | 技术文档配图 |

仿真平台的说明书、调试手册与结构图在 [robomini_sim](https://github.com/AustinFengbx/robomini_sim) 根目录：`MANUAL.md`、`DEBUG_GUIDE.md`、`STRUCTURE.md`。

## 八、离线自检

不依赖仿真，验证灯效判定与位姿解算：

```bash
~/ros2_ws/install/vision_node_cpp/lib/vision_node_cpp/vision_selftest
```

预期 7 组用例全部通过。
