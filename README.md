<p align="center">
  <img src="docs/images/modi.png" alt="墨的智能 MODI" width="258">
</p>

<h1 align="center">MODI VR Teleop</h1>

<p align="center"><strong>用 Quest 3 手柄遥操作单臂或双臂，支持 MODI SDK 和 ros2_control</strong></p>

<p align="center">
  <img src="docs/images/badges.svg" alt="v0.1.0 · Linux · x86_64 / ARM64 · ROS 2 Humble · WebXR · 200 Hz">
</p>

<p align="center">
  <strong><a href="#demo">真机演示</a> · <a href="#drivers">驱动选择</a> · <a href="#structure">项目结构</a> · <a href="#install">安装编译</a> · <a href="#connect">连接头显</a> · <a href="#performance">性能实测</a> · <a href="docs/使用指南.md">使用指南</a></strong>
</p>

<a id="demo"></a>
## 真机演示

<p align="center"><strong>双臂同步开合</strong></p>

<p align="center">
  <img src="docs/clips/dual-reach.gif" width="640" alt="双臂同步向外展开再收回">
</p>

| 单臂抬升与变向 | 双手交替转腕 |
| :---: | :---: |
| ![单臂抬升与变向](docs/clips/single-arm.gif) | ![双手交替转腕](docs/clips/wrist-turns.gif) |

| 右臂下探与提起 | 末端短程连续换向 |
| :---: | :---: |
| ![右臂向下探取再抬起，模拟抓取动作](docs/clips/reach-lift.gif) | ![机械臂末端在小范围内连续往返](docs/clips/short-reversals.gif) |

<a id="drivers"></a>
## 驱动选择

按住侧握键，机械臂跟随手柄相对握持起点的平移和旋转。松开后可以收回手柄，重新握住时从机械臂当前位置继续。左右手各有独立的起点。

两种驱动共用 WebXR 采集、手腕标定、One Euro 滤波和相对位姿映射。**根据机器人使用的控制系统，选择一种驱动即可。**

| 使用环境 | `robot.driver` | 机器人配置来源 | 下发目标 |
| --- | --- | --- | --- |
| MODI System | `modi_sdk` | 通过 SDK 查询模型和关节限位 | `ServoLine` 世界系末端位姿 |
| ROS 2 遥操作控制器 | `ros2_control_interface` | 控制器包提供的型号配置文件 | `Target` 握持相对位姿 |

逆运动学、关节控制和制动由各自的机器人控制器执行。各部分所在目录见[两条控制链路](docs/使用指南.md#control-paths)。

<a id="structure"></a>
## 项目结构

```text
modi_vr_teleop/
├── config/             # 驱动选择、手柄和夹爪参数
├── interfaces/         # ROS 2 遥操作消息定义
├── scripts/            # 启动遥操作、演示和录制
├── src/                # 遥操作源码
│   ├── web/            # 头显页面与手柄采集
│   ├── communication/  # 设备配对与网络通信
│   ├── control/        # 手柄滤波与位姿映射
│   └── robot/drivers/  # MODI SDK 和 ros2_control 驱动
└── docs/               # 使用指南、演示动图和性能图表
```

<a id="install"></a>
## 安装编译

**用 CoArm7 运行双臂仿真时，请从 [CoArm7 VR 仿真指南](https://github.com/modi-robot/modi_coarm7_ros2/blob/main/docs/VR_FAKE.md) 开始。** 指南包含两个仓库的克隆命令、依赖安装、联合编译和头显连接。

下文适用于单独体验手柄输入，或通过 [MODI SDK](#sdk) 连接已运行的 MODI System。如需在同一份安装中切换驱动，见[双驱动构建](docs/使用指南.md#both)。

### 公共环境

使用 Ubuntu 22.04 和 ROS 2 Humble（ROS Base 或 Desktop）。两种驱动共用一个 ROS 2 前端。SDK 路径不需要安装 ros2_control，ROS 控制器路径也不需要安装 MODI SDK。

在新终端创建工作区，后续命令均在 `~/modi_vr_ws` 执行。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install git build-essential cmake python3 python3-colcon-common-extensions \
  libeigen3-dev libboost-system-dev libjsoncpp-dev libssl-dev \
  ros-humble-ament-cmake ros-humble-ament-index-cpp ros-humble-rclcpp \
  ros-humble-geometry-msgs ros-humble-sensor-msgs ros-humble-diagnostic-msgs \
  ros-humble-ament-cmake-gtest ros-humble-ros2run ros-humble-ros2pkg \
  ca-certificates curl openssl iproute2 util-linux
mkdir -p ~/modi_vr_ws/src
cd ~/modi_vr_ws
git clone https://github.com/modi-robot/modi_vr_teleop.git src/modi_vr_teleop
```

<a id="sdk"></a>
### 方案 A · MODI SDK

编辑 [config/vr_teleop.yaml](config/vr_teleop.yaml)，保留 `robot.driver: "modi_sdk"`。将 `robot.robot_id` 的占位值 `none` 改为 MODI System 的机器人 ID，核对 `robot.domain_id` 和回位角。夹爪控制默认关闭。

```bash
sudo apt install ros-humble-fastrtps
export MODI_VR_DRIVER=modi_sdk
colcon build --packages-select modi_vr_teleop --cmake-clean-cache --cmake-args \
  -DMODI_SDK_PROVIDER=RELEASE -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

首次编译自动下载对应架构的 [MODI SDK v0.0.11](https://github.com/modi-robot/modi_sdk/releases/tag/v0.0.11) 并校验 SHA-256。下载超时时可手动解压该版本，在上面 `-DCMAKE_BUILD_TYPE=Release` 后加上 `-DMODI_SDK_ROOT=/绝对路径/解压目录`，该目录应直接包含 `manifest.json`。

请在配套机器人或仿真环境中启动兼容的 MODI System。SDK 发布包提供客户端库。VR 节点从运行中的系统读取模型和限位，成功后才会显示[头显连接地址](#connect)。

```bash
ros2 run modi_vr_teleop run_modi_vr_teleop.sh
```

<a id="ros2-control"></a>
### 方案 B · ros2_control

仓库自带输入演示和三份 ROS 2 消息定义，分别用于发送[手柄目标](interfaces/vr_teleop_msgs/msg/Target.msg)、读取[机器人状态](interfaces/vr_teleop_msgs/msg/State.msg)和确认[跟随恢复状态](interfaces/vr_teleop_msgs/msg/RecoveryStatus.msg)。编译时保留下面两个搜索路径，让 colcon 同时找到前端和消息包。

```bash
sudo apt install libyaml-cpp-dev python3-yaml ros-humble-rclcpp-action \
  ros-humble-control-msgs ros-humble-controller-manager-msgs \
  ros-humble-rclpy ros-humble-ament-index-python ros-humble-std-msgs \
  ros-humble-builtin-interfaces ros-humble-rosidl-default-generators \
  ros-humble-rosidl-default-runtime
export MODI_VR_DRIVER=ros2_control_interface
colcon build --base-paths src/modi_vr_teleop src/modi_vr_teleop/interfaces \
  --packages-up-to modi_vr_teleop --cmake-clean-cache \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

**只体验手柄输入**时，无需修改配置或安装机器人控制器。运行下列命令并[连接头显](#connect)。按住侧握键移动手柄，终端会显示左右手的相对位移和转角。演示使用独立话题和模拟反馈，未配置回位，不会驱动机械臂。

```bash
ros2 run modi_vr_teleop demo_ros2.py
```

接入其他机械臂需要支持 `Target.POSE_V1` 的控制器和[型号配置](docs/使用指南.md#profile)。

<a id="connect"></a>
## 连接头显

若机器人启动器已包含 VR 节点，直接使用它打印的地址，无需重复启动。修改源码中的配置后，请重新编译并加载 `install/setup.bash`。两种驱动的参数见[首次配置](docs/使用指南.md#configuration)。

让头显与运行节点的主机接入可互访的可信局域网。在 **Quest 浏览器** 打开终端显示的 HTTPS 地址，核对证书指纹并输入 8 位配对码。松开两侧握键和摇杆，点击 **Start Teleop**。

| 手柄动作 | 功能 |
| --- | --- |
| 按住侧握键并移动 | 对应侧跟随。松开后结束这次握持 |
| 按住左手 X 或右手 A | 精细控制，平移和转角缩小到 25% |
| 松开两侧握键，等停稳后按下对应摇杆 | 请求该侧回到已配置的姿态 |
| 握持时扣动食指扳机 | 控制已启用的同侧夹爪 |

实机测试前，请核对目标设备、回位路径、工作区域和急停状态，确保只有一个控制系统接管机器人。结束时先松开侧握键，确认停稳后退出头显会话，在节点终端按 `Ctrl+C`。**退出 VR 不会给机器人下电。** [手腕标定与按键图](docs/遥操作系统设计与使用说明.md#start) · [连接异常排查](docs/遥操作系统设计与使用说明.md#troubleshooting)

<a id="performance"></a>
## ROS 2 真机实测

本次测试使用 CoArm7 双侧裸臂，VR 前端和 ros2_control 控制器在同一台 ARM64 主机运行。记录时长 **151.365 秒**，采用相对位姿跟踪与虚拟腕点。数据来自此前的 ROS 2 FULL 版，适用范围限于这次测试。

### 控制周期与前端耗时

30,273 个控制间隔的平均频率为 **200.00 Hz**，间隔 P99 为 **5.016 ms**。另有 4,985 帧有效手柄目标，从板端收到输入到发布后记录的耗时中位数为 **0.537 ms**。这段时间不含头显采样、无线传输或机械臂运动。

![ROS 2 控制周期间隔和前端处理耗时分布](docs/images/ros2-timing.png)

### 平移与转腕跟随

下图展示右臂连续 6 秒的运动。表中的滞后量根据全程双臂有效运动窗口估计，以**映射后的手柄目标**为起点。关节指令和编码器反馈分别经过正运动学换算到同一控制点。

| 动作 | 目标 → 关节指令 | 目标 → 实测反馈 |
| --- | ---: | ---: |
| 平移 | 10 ms | 125 ms |
| 旋转 | 15 ms | 110 ms |

![右臂第 49 至 55 秒平移与旋转的目标、指令和编码器反馈速度](docs/images/ros2-tracking.png)

[统计方法与适用范围](docs/使用指南.md#metrics) · [录制与分析](docs/使用指南.md#recording)

## 更多文档

- [使用指南](docs/使用指南.md)涵盖驱动构建、型号配置、夹爪控制和录制。
- [系统设计与使用说明](docs/遥操作系统设计与使用说明.md)介绍坐标变换、跟随逻辑、接口与故障排查。
- [配置文件](config/vr_teleop.yaml)包含手柄滤波、映射倍率、回位姿态和驱动设置。

## 许可与致谢

项目采用 [Apache License 2.0](LICENSE)。WebXR 采集、手腕标定和位姿映射部分改编自 [vr-teleop-kit](https://github.com/Dream-Machines-Robotics/vr-teleop-kit)，详见[来源与修改说明](docs/遥操作系统设计与使用说明.md#credits)。
