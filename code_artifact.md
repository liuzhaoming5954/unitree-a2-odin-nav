# 管廊巡检机器人软件系统详细设计文档

**适用硬件**：宇树 A2（Unitree A2，含 PC1 运控单元 + PC3 算力开发单元） + 留形 ODIN1（机载导航，USB 3.0 接入 PC3） + 留形 Q9000（前期离线测绘） + 松灵 PiPER 六轴机械臂（USB-to-CAN `1d50:606f` 接入 PC3）  
**基础框架**：`ManifoldTechLtd/Odin-Nav-Stack2`（ONS2） + `unitreerobotics/unitree_sdk2` + `agilexrobotics/piper_ros`（`humble` 分支最小 vendoring + ROS 2 Jazzy 适配）  
**应用场景**：1 km 地下综合管廊（含上下斜坡、窄通道、弱网环境）  
**开发与部署模式**：本机（`x86_64`）开发与离线回放验证 → 部署至 A2 PC3（ARM64 8 核 Cortex‑A78AE，Jetson L4T `R36.5.0`）容器化全机载自主运行  
**文档版本**：v1.13（新增远程 ODIN1 建图与数据回传一键脚本 `scripts/a2_map.sh`：覆盖推荐的 `.olx` 离线录制/回传/XAI 后处理转换 `convert --push` 与备选的 ROS 2 机载 `online` 在线建图全闭环，并在 `verify_a2.sh` 增加 `--dry-run` 与离线 `convert` 门禁；v1.12 新增 Web 控制台 PiPER 末端「按住连续点动」（`jog_xyz_hold`：工作空间边界与跟随偏差保护 `jog_hold_max_tracking_error_m`，与关节按住互斥），PiPER 驱动逐帧日志由 INFO 降为 DEBUG 及对应门禁；v1.11 新增 Web 控制台 PiPER 关节「按住连续点动」（`jog_joint_hold`：保活超时 `jog_hold_timeout_sec`、跟随偏差保护 `jog_hold_max_tracking_error_rad`、`press_id` 乱序保护）及对应门禁；v1.10 新增上位机一键启动器 `ons2_a2_web.sh`、PiPER 预设位示教与现场存储（`save_preset`、Launch 参数 `presets_file`、`robots/a2/arm_presets.yaml`）及对应门禁与部署排除规则；v1.9 新增松灵 PiPER 机械臂 PC3 `gs_usb.ko` CAN 驱动、`piper_msgs`/`piper`/`a2_arm_bridge` 桥接包、`web_console` 上位机机械臂控制面板与 HTTP API、`--with-arm`/`--with-can` 启停部署与 `verify_a2.sh` 校验同步）

---

## 1. 系统边界与阶段规划

### 1.1 本期开发范围（Phase 1：自主行走闭环）
1. 搭建多架构（本机 `x86_64` / PC3 `arm64`）ROS 2 Jazzy 容器化环境，落实 **ROS 2 FastDDS 本机发现隔离 + `unitree_sdk2` CycloneDDS 专口直连 PC1** 的双栈正交通信架构。
2. 在 PC3 宿主机配置 ODIN1 USB 权限与容器透传，接入 `ros2_ws/src/odin_ros_driver`（ARM64 链接 `liblydHostApi_arm.a`），以标准 `/odin1/*` 话题输出建图与重定位数据流。
3. 在 `ros2_ws/src/` 下开发 `a2_cmd_vel_bridge`（参考 `sw01_ros_control` 架构），对接 `unitree::robot::a2::SportClient` 高层运动控制接口，实现看门狗、急停、限幅与仿真隔离。
4. 新增 `robots/a2/` 专属平台档案（按 `robots/_template/robot.yaml` 与 `robots/sw01/` 规范），通过 ONS2 现有 `ons2_bringup/launch/bringup.launch.py` 与 `scripts/ons2_a2.sh` 接入；完成机身包络、`odin1_base_link -> base_link` 外参、窄道防死锁与斜坡高度切片适配。
5. 在 `ros2_ws/src/` 下开发 `inspection_hook` 占位节点，订阅 `mission_manager`（`/waypoint_manager/status` 与 `/waypoint_manager/mission_feedback`）的 `DWELLING` 状态触发巡检逻辑，为后期载荷预留标准控制路径。
6. 集成松灵 PiPER 六轴机械臂人工操控闭环：PC3 宿主机离线构建 `gs_usb.ko` 并固定映射为 `can_piper`（`1 Mbps`）；容器内接入最小 vendoring 包 `piper_msgs`/`piper` 与安全桥接包 `a2_arm_bridge`；上位机 `web_console`（`:18090`）新增使能/失能、定姿暂停、折叠收拢、预设位置、XYZ ± 点动、关节微调与夹爪开合交互（与 `inspection_hook` 解耦，不做自动巡检触发臂动）。

### 1.2 后期扩展范围（Phase 2：巡检载荷与自动化作业，本期仅预留接口）
- 双光谱云台（可见光 + 红外热成像）预置位控制与抓拍。
- 多合一气体检测仪串口/CAN 数据采集与阈值告警。
- 断网本地缓存（SQLite/JSON）与回网自动同步。

---

## 2. 运行环境、双机架构与网络拓扑

### 2.1 软件栈与 DDS 正交双栈隔离（依据 PC3 实测信息与源码修订）
- **机载部署目标（PC3）**：主机名 `tegra-ubuntu`，**ARM64（`aarch64`）8 核 Cortex‑A78AE**（最高 `1.984 GHz`）、内存 ~`15 GiB`（另有 `7.6 GiB` ZRAM）、`2 TB` NVMe SSD（可用 ~`1.8 TiB`）；内核 `5.15.185-tegra`，**Jetson Linux L4T `R36.5.0`**，宿主机 Python `3.10.12` 且 `/opt/ros` 未安装 ROS；登录用户 `unitree`，维护 Wi‑Fi `192.168.1.4/24`，机内网桥 `br0` 为 `192.168.123.164/24`。
- **本地开发主机**：`x86_64` 架构主机（Ubuntu 24.04 + ROS 2 Jazzy 或 Docker），用于编码、`SIMULATION_MODE` 单测与 rosbag 离线回放验证。
- **ROS 版本与异构容器运行时**：由于 PC3 宿主机为 L4T `R36.5.0` 且无原生 ROS，本机与 PC3 **统一使用 Docker 运行 ROS 2 Jazzy**（启用 `network_mode: host`、`privileged: true`、`ipc: host` 及 `/dev/bus/usb` 透传）。因本机（`amd64`）与 PC3（`arm64`）异构，**禁止直接将本机 `amd64` 镜像导入 PC3**，应在 PC3 上本地构建 `ons2-a2:jazzy-arm64`（或在本机通过 `docker buildx --platform linux/arm64` 交叉构建后导入）。
- **DDS 双栈正交隔离（关键约束）**：
  - 实查 `unitree_sdk2/cmake/unitree_sdk2Targets.cmake` 确认：`unitree_sdk2` 静态库强制链接自身 `thirdparty/lib/<arch>/libddsc.so` 与 `libddscxx.so`（PC3 使用 `aarch64` 目录）。而 ONS2 ROS 2 栈原生基于 **FastDDS（`rmw_fastrtps_cpp`）**，并在 `bringup.launch.py` 与 `web_console/run.py` 自动加载大点云传输配置 `odin_cloud_filter_fastdds.xml`。
  - **禁止在 ROS 2 侧开启 `rmw_cyclonedds_cpp` 或设置全局 `CYCLONEDDS_URI`**：否则 `a2_cmd_vel_bridge` 进程会同时加载 ROS 2 与 `unitree_sdk2` 两套 `libddsc.so` 引发符号/ABI 冲突，且会干扰宇树 SDK 的网卡绑定。
  - **正确划分**：
    1. **ROS 2 内部栈**：使用默认 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，`ROS_DOMAIN_ID=98`（与 ONS2 `ons2_lib.sh` 默认值一致），并设置 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`，将点云/图像等全部 ROS 2 内部流量锁在 PC3 回环 `lo`，**不向 `br0` 或 Wi‑Fi 广播**。
    2. **`unitree_sdk2` 运控栈**：仅在 `a2_cmd_vel_bridge` 内部通过 `ChannelFactory::Instance()->Init(0, network_interface)` 使用自带 CycloneDDS Domain `0`，绑定 PC3 连接 PC1（`192.168.123.161`）的 **`br0`（`192.168.123.164`）** 网桥。

### 2.2 宇树 A2 硬件与网络接口分配
| 设备 / 接口 | IP / 物理连接 | 通信协议 / 作用 |
|---|---|---|
| **A2 PC1（运控单元）** | `192.168.123.161`（内部网段） | 底层实时运动控制核心，官方锁定不可 SSH 登录 |
| **PC3 机内网桥 `br0`** | `192.168.123.164/24` | 连接 PC1 所在 `192.168.123.0/24` 内部网段，**专供 `a2_cmd_vel_bridge` 的 `unitree_sdk2`（Domain 0）使用**（`network_interface: auto` 自动识别） |
| **PC3 维护 Wi‑Fi** | `192.168.1.4/24` | 本机 SSH 登录、`rsync` 代码部署与 Web（`:18090`）/ Rosbridge（`:9090`）/ Foxglove（`:8765`）调试；**进入管廊断网后由 PC3 全机载独立闭环** |
| **PC3 USB 3.0** | 直连留形 ODIN1 模组 | 点云、里程计、RGB 数据；供电独立接 A2 12V/24V 电源口；宿主机安装 udev 规则（常见 VID/PID `2207:0019`）并透传 `/dev/bus/usb` 至容器 |
| **PC3 USB-to-CAN (`can_piper`)** | USB 适配器（`1d50:606f`）连接 PiPER 机械臂 | 宿主机加载 `gs_usb.ko` 并映射为固定网卡 **`can_piper`（`1 Mbps`）**，与 Jetson 板载 `can0`（`mttcan`）隔离；容器 `host` 网络直接访问，专供 `/piper/piper_single_ctrl` 通信 |

### 2.3 数据流与运行边界架构
```text
┌────────────────────────────── 宇树 A2 PC3 (tegra-ubuntu, ARM64 L4T R36.5.0) ───────────────────────────────┐
│                                                                                                             │
│  [ODIN1 模组] ──(USB 3.0 + udev 透传)──► Docker 容器 (ROS 2 Jazzy arm64, FastDDS, DOMAIN=98, LOCALHOST)    │
│                                          ├── odin_ros_driver (odin1_ros2.launch.py)                         │
│                                          │     ├── /odin1/odometry, /odin1/cloud_slam, /odin1/image/...     │
│                                          │     └── /tf (odom -> map [重定位], odom -> imu)                  │
│                                          ▼                                                                  │
│                           [ons2_bringup: odin_cloud_temporal_filter -> pc_to_scan -> sliding_map]           │
│                                          │ (/scan_360, /sliding_map, /map)                                  │
│                                          ▼                                                                  │
│                           [map_planner (A*) + neupan_ros (MPC/DUNE) + mission_manager + atomic_move]        │
│                              ├── /cmd_vel ──────────────────────► [a2_cmd_vel_bridge]                       │
│                              │                                       │ (unitree::robot::a2::SportClient,    │
│                              │                                       │  内置 CycloneDDS Domain 0)          │
│                              │                                       ▼                                      │
│                              │                               PC3 网桥 br0 (192.168.123.164) ──► [PC1 .161]  │
│                              ├── /waypoint_manager/status (DWELLING) ──► [inspection_hook]                  │
│                              │                                                                              │
│  [web_console (:18090)] ◄──(/a2/arm/{state,command,enable,stop}, FastDDS 98)──► [a2_arm_bridge]            │
│                                                                                     │ (/piper/*)            │
│                                                                                     ▼                       │
│  [PiPER 六轴机械臂] ◄─────────────(宿主机 gs_usb: can_piper @ 1 Mbps)─────────── [piper_single_ctrl]        │
└─────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
        ▲                                                                   │
        │ SSH / rsync 部署 (unitree@192.168.1.4)                            │ Web (:18090) / Foxglove (:8765)
        │                                                                   ▼
   [本机开发端 (x86_64): 本地 Jazzy / Docker 编码 + SIMULATION_MODE 测试 + rosbag 离线回放]
```

---

## 3. 坐标系与 TF 树规范（依据 `host_sdk_sample.h` 与 `bringup.launch.py` 核对）

严格遵循 ONS2 与 ROS 右手系（X 向前，Y 向左，Z 向上），**注意传感器节点与方向定义**：

```text
map
 └── odom                      # 由 odin_ros_driver 发布重定位变换 (odom -> map) 及里程计 (odom -> imu)
      └── imu                  # ODIN1 内部 IMU 原点
           └── odin1_base_link # ons2_bringup 发布静态 TF (imu -> odin1_base_link, 零偏移)
                ├── odin1_lidar_link
                │    └── odin1_camera_link
                └── base_link  # ons2_bringup 根据 robot.yaml geometry.sensor_mount 发布
                     ├── gimbal_link # [Phase 2 预留] 双光谱云台安装位置
                     └── gas_link    # [Phase 2 预留] 气体检测仪安装位置
```

- **外参约定方向**：在 `robots/a2/robot.yaml` 的 `geometry.sensor_mount` 中，`parent: odin1_base_link`、`child: base_link`（即 `base_link` 在 `odin1_base_link` 下的位置；例如 ODIN1 装在机身中心前上方 `0.35 m` 处，则 `x: -0.35`）。实测标定值置于 `robots/a2/robot_calibration.yaml`（或在部署时作为独立覆盖），防止被本机开发同步覆盖。
- **⚠️ 下倾安装与 `pitch` 支持提示**：实查 `scripts/lib/robot_profile.py`（`sensor_mount_config`）与 `ons2_bringup/launch/bringup.launch.py`（`_include_profile_nodes`），目前 `geometry.sensor_mount` **仅解析 `x, y, z, yaw`，不支持 `roll, pitch`**。若 A2 上 ODIN1 采用 `5°–10°` 下倾安装：
  1. 需先在 PC3 实测确认 ODIN1 输出的 `odom -> imu` / `/odin1/cloud_slam` 是否已通过内部 IMU 按重力水平对齐；
  2. 若点云随安装倾角倾斜导致平面地面切入 `/scan`，需在 `robot_profile.py` 与 `bringup.launch.py` 扩展 `pitch` 旋转支持，或改用水平安装配合 `navigation.min_height` 过滤地面回波。

---

## 4. 代码目录结构与部署边界

基于 `Odin-Nav-Stack2` 实际仓库布局（`ros2_ws/` 为 ROS 2 Jazzy 工作区，`robots/` 存放各机型档案，`scripts/` 存放启动与辅助库），不修改原有 `robots/go2/` 与 `robots/sw01/`，按以下结构扩展：

```text
Odin-Nav-Stack2/
├── docker/
│   └── a2/
│       ├── Dockerfile.a2                # 基于 ROS 2 Jazzy (arm64/amd64)，预装 ONS2 依赖（含 libssl-dev）与 unitree_sdk2
│       └── docker-compose.a2.yml        # host 网络、USB 透传、固定挂载路径与 FastDDS 隔离环境变量
├── scripts/
│   ├── ons2_a2.sh                       # A2 整栈一键启动脚本（参考 ons2_sw01.sh，复用 ons2_lib.sh）
│   ├── ons2_a2_stop.sh                  # A2 整栈停止脚本（参考 ons2_sw01_stop.sh）
│   ├── ons2_a2_web.sh                   # 上位机一键启动器：默认真实 ODIN1 + 底盘桥 + PiPER 机械臂桥 + Web 控制台 + Foxglove（--dry-run 仅打印参数）
│   ├── a2_map.sh                        # 远程工程师 ODIN1 一键建图与数据回传脚本（支持 olx 离线采集回传 / online 机载出图 / convert --push）
│   ├── deploy_to_a2.sh                  # 本机一键 rsync 同步至 PC3（默认 unitree@192.168.1.4，支持 --build / --build-all）
│   ├── install_odin_udev.sh             # PC3 宿主机安装 ODIN1 USB udev（权限/禁挂起）、usbfs_memory_mb 持久化与 5000M 校验脚本
│   ├── install_piper_can.sh             # PC3 宿主机编译/加载 gs_usb.ko 并固化 99-piper-can.rules (can_piper @ 1 Mbps)
│   └── verify_a2.sh                     # 一键门禁脚手架（只读区/红线静态检查 + 双模式构建单测 + web_console 单测 + Launch 契约校验）
├── web_console/                         # PC3 上位机浏览器控制台 (:18090)，含 PiPER 机械臂后端 arm.py 与 /api/arm/* 接口
├── robots/
│   └── a2/                              # 宇树 A2 专属档案（遵循 ROBOT_PROFILE.md schema）
│       ├── .gitignore                   # 忽略现场独占 robot_calibration.yaml 与合并文件 .robot_effective.yaml
│       ├── robot.yaml                   # 尺寸、默认外参、bridge.ros2 参数、高度切片与规划器配置
│       ├── robot_calibration.yaml.example # PC3 现场标定覆写模板（复制为 robot_calibration.yaml，同步时跳过）
│       ├── arm_presets.yaml             # [现场生成] Web 控制台示教的机械臂预设位（部署同步时排除，删除即恢复默认值）
│       └── neupan/
│           ├── config.yaml              # NeuPAN ROS 适配参数（参考 robots/sw01/neupan/config.yaml）
│           └── planner.yaml             # NeuPAN MPC 与解析 DUNE 外形（参考 robots/sw01/neupan/planner.yaml）
└── ros2_ws/
    └── src/
        ├── odin_ros_driver/             # 已有子模块（发布 /odin1/* 话题与 odom->imu/map TF）
        ├── a2_cmd_vel_bridge/           # [C++] /cmd_vel -> unitree_sdk2 (A2 SportClient) 桥接包
        │   ├── CMakeLists.txt
        │   ├── package.xml
        │   ├── config/
        │   │   └── bridge_params.yaml   # 手动单节点启动默认参数（与 robot.yaml 保持一致）
        │   ├── launch/
        │   │   └── a2_control.launch.py # 接收 robot_profile.py 注入的桥接标量参数（参考 sw01_control.launch.py）
        │   ├── include/a2_cmd_vel_bridge/
        │   │   ├── chassis_sdk.hpp      # 抽象底盘接口（便于 GTest Mock 与 SIMULATION_MODE）
        │   │   └── a2_bridge.hpp        # 核心状态机、看门狗、急停与限幅逻辑
        │   ├── src/
        │   │   ├── sim_chassis_sdk.cpp  # 纯仿真后端（零 SDK/DDS 依赖，支持 runtime simulation_mode）
        │   │   ├── unitree_a2_sdk.cpp   # unitree::robot::a2::SportClient 封装（编译时可由 -DSIMULATION_MODE=ON 隔离）
        │   │   ├── a2_bridge.cpp
        │   │   └── a2_cmd_vel_bridge_main.cpp
        │   └── test/
        │       ├── fake_chassis_sdk.hpp
        │       ├── test_a2_bridge.cpp   # 本机无真机可执行的 GTest 单元测试
        │       └── test_a2_control_launch.py # Launch 强类型参数与 robot.yaml 对齐校验
        └── inspection_hook/             # [Python] 巡检业务钩子占位包
            ├── package.xml
            ├── setup.py
            ├── setup.cfg
            ├── resource/inspection_hook
            ├── inspection_hook/
            │   ├── __init__.py
            │   ├── inspection_logic.py  # 纯状态追踪与 DWELLING 访问去重（支持 PAUSED -> DWELLING 不重触发）
            │   └── mock_inspection_node.py
            └── test/
                └── test_inspection_hook.py
        ├── piper_msgs/                  # [CMake/rosidl] PiPER 机械臂消息与使能服务（PiperStatusMsg, PosCmd, Enable）
        ├── piper/                       # [Python] PiPER SocketCAN 驱动节点（补丁：exit_on_can_loss=False、gripper 限幅顺序修复、逐帧日志降为 DEBUG）
        └── a2_arm_bridge/               # [Python] /a2/arm/* <-> /piper/* 安全限幅、轨迹插值、急停定姿与仿真桥接
            ├── config/arm_params.yaml   # 关节角/工作空间边界、单步点动阈值、按住点动保活/跟随偏差阈值与 stow/ready/zero 默认预设位（可被示教值按名覆盖）
            ├── launch/a2_arm.launch.py  # 拉起 /piper/piper_single_ctrl（默认 auto_enable=false）与 a2_arm_bridge；presets_file 指定示教存储文件
            ├── a2_arm_bridge/
            │   ├── arm_logic.py         # 纯逻辑状态机、XYZ/关节平滑插值、按住点动（保活超时/限位/工作空间边界/跟随偏差结束）、四元数->欧拉角与 save_preset 示教
            │   ├── preset_store.py      # 示教预设位的现场存储（原子写入、启动时按名合并）
            │   └── a2_arm_bridge_node.py
            └── test/
                ├── test_a2_arm_bridge.py # Launch 参数、使能/停止服务、示教落盘/重载与按住点动（关节/末端）经命令话题执行的节点级测试
                ├── test_arm_presets.py   # 示教逻辑与存储模块单测（不依赖 ROS）
                ├── test_arm_jog_hold.py # 关节按住点动：保活超时、限位、跟随偏差、互锁与 press_id 乱序单测（不依赖 ROS）
                └── test_arm_xyz_hold.py # 末端按住点动：保活超时、工作空间边界、跟随偏差、与关节按住互斥及 press_id 分种类计数单测（不依赖 ROS）
```

---

## 5. 核心模块详细设计

### 5.1 `a2_cmd_vel_bridge`（C++ 运动控制桥接节点）

#### 1. `unitree_sdk2` A2 真实接口对齐（依据 `unitree_sdk2/include/unitree/robot/a2/sport/`）
- **头文件与客户端**：`#include <unitree/robot/a2/sport/sport_client.hpp>`，实例化 `unitree::robot::a2::SportClient`。
- **关键方法**：`BalanceStand()`、`StandUp()`、`StandDown()`、`RecoveryStand()`、`Damp()`、`Move(float vx, float vy, float vyaw)`、`StopMove()`、`SwitchGait(int gait_type)`、`GetState(std::map<std::string, std::string>&)`。（注：A2 `SportClient` **没有** Go2 的 `FreeWalk()`、`FreeAvoid()`、`ClassicWalk()`。）
- **状态反馈话题**：A2 高层状态 DDS 话题为 **`"rt/lf/sportmodestate"`**（消息类型为 `unitree_go::msg::dds_::SportModeState_`，比 Go2 的 `"rt/sportmodestate"` 多 `/lf/` 前缀）。
- **DDS 网卡解析**：参考 `ros_ws/src/unitree_control/src/unitree_vel_controller.cpp`，支持参数显式指定 `network_interface`（推荐），或在设为 `"auto"` 时自动扫描 `192.168.123.0/24` 网段对应的网卡后调用 `ChannelFactory::Instance()->Init(0, iface)`。

#### 2. ROS 2 接口与参数注入规范
为兼容 ONS2 `scripts/lib/robot_profile.py` 的参数注入规则（`bridge.common -> bridge.native -> bridge.ros2` 合并后的每个标量键会作为 launch 参数传给 `a2_control.launch.py`）：
- **Launch 参数与类型转换**：参考 `sw01_ros_control/launch/sw01_control.launch.py`，在 `a2_control.launch.py` 中声明全量标量参数并转换为节点所需的 `str` / `float` / `int` / `bool` 类型。
- **话题与服务**：

| 类型 | 名称 | 消息/服务类型 | 说明 |
|---|---|---|---|
| Sub | `/cmd_vel`（可配置） | `geometry_msgs/msg/Twist` | 订阅 ONS2 速度指令 |
| Sub | `/a2/estop` | `std_msgs/msg/Bool` | `true` 触发软件急停并锁死（调用 `StopMove()`），`false` 解除 |
| Pub | `/a2/bridge_status` | `std_msgs/msg/String` | 发布状态：`IDLE` / `MOVING` / `WATCHDOG_TIMEOUT` / `ESTOP` |
| Pub | `/a2/sport_mode_state` | `std_msgs/msg/Float32MultiArray` | 转发底层 `rt/lf/sportmodestate` 关键诊断状态（error_code, mode, gait_type, vel 等） |
| Srv | `/a2/set_climb_mode` | `std_srvs/srv/SetBool` | 切换常规步态与爬坡步态（调用 `SwitchGait(...)`）。`sport_client.hpp` 定义了 `ID_DEFAULT_MODE = 3`、`ID_CLIMB_MODE = 5`，**Stage 1 实机调试时须先用 `a2_sport_client` 例程实测确认 `SwitchGait` 传参枚举值** |

#### 3. 状态机、安全门控与离线单测
- **控制频率**：独立 `50 Hz` 循环下发，与 `/cmd_vel` 回调线程解耦。
- **启动安全策略**：默认不在节点启动瞬间自动执行 `StandUp()` / 主动移动（参数 `stand_on_start: false`），要求先由人工通过遥控器确认站立就绪且周围无人员/障碍物后再进入运动控制；保留物理遥控器最高优先级。
- **速度限幅与死区**：
  - 前后 `vx ∈ [-0.3, 0.6] m/s`，横移 `vy ∈ [-0.3, 0.3] m/s`（A2 支持横移，`supports_strafe: true`），角速度 `vyaw ∈ [-0.5, 0.5] rad/s`（由 `robot.yaml` 注入）。
  - 死区阈值 `deadzone: 0.02`：小于阈值直接置 `0.0` 并转为 `StopMove()` / 零指令，防止静止时关节高频微抖。
- **看门狗保护（Watchdog）**：若 `now - last_cmd_time_ > cmd_vel_timeout`（默认 `0.4 s`），状态切为 `WATCHDOG_TIMEOUT`，立即调用 `StopMove()`。
- **急停与退出**：收到 `/a2/estop == true` 或 `SIGINT`/`SIGTERM` 时立即调用 `StopMove()`。
- **本机离线仿真与单元测试**：通过 `ChassisSdk` 抽象基类隔离 SDK 调用，支持 `-DSIMULATION_MODE=ON`（不链接真实网口或由 Mock 实现），在本机通过 `colcon test` 执行限幅、死区、看门狗与急停的 `GTest` 验证。

---

### 5.2 `robots/a2/` 平台档案与参数适配（依据 `ROBOT_PROFILE.md` 与 `sw01` 模板）

#### 1. `robots/a2/robot.yaml` 核心配置项
- **坐标系与话题**（对齐 ONS2 契约）：
  - `frames`: `map: map`, `odom: odom`, `base: base_link`, `sensor: odin1_base_link`
  - `topics`: `odom: /odin1/odometry`, `scan: /scan`, `scan_360: /scan_360`, `cmd_vel: /cmd_vel`
- **机身包络与自遮挡掩码**（注入 `sliding_map_node`）：
  - 宇树 A2 站立参考尺寸 `0.82 m (长) × 0.44 m (宽) × 0.57 m (高)`。
  - `geometry.footprint`: `mode: polygon`, `length: 0.82`, `width: 0.44`, `margin: 0.09`（对应 `1.00 m × 0.62 m` 掩码）。
  - `geometry.supports_strafe: true`。
- **斜坡点云过滤（通过 `pc_to_scan`，而非 `sliding_map` 法向量）**：
  - `bringup.launch.py` 固定加载共享 `sliding_map/config/sliding_map.yaml`（`sliding_map` 仅做 2D 扫描累积与足迹掩码，无斜坡法向量分割）。
  - 斜坡防误检在 `robots/a2/robot.yaml` 的 **`navigation.min_height` / `navigation.max_height`** 配置，作用于 `pc_to_scan`（以 `odin1_base_link` 原点为 Z=0 基准，`有效障碍高度 = 传感器安装高度 + min_height/max_height`）。
  - **调优原则**：按实机 ODIN1 安装高度设置 `min_height`，使检测下沿位于**地面以上 `0.15–0.25 m`**（抬高下限避开斜坡地面反射）；设置 `max_height` 使检测上沿覆盖至约 **`1.1 m`**（预留机身 + 后期双光谱云台总高度）。（注：`robot.yaml` 同步前先确认 PC3 安装情况后再在 `robot_calibration.yaml` 微调）

#### 2. NeuPAN 参数适配（`robots/a2/neupan/`）
- **`planner.yaml`**（参考 `robots/sw01/neupan/planner.yaml`）：
  - `robot.kinematics: 'diff'`，`robot.length: 1.00`，`robot.width: 0.62`（含余量），`robot.max_speed: [0.6, 0.5]`，`ref_speed: 0.45`。
  - 保持 `pan.dune_use_analytic: true`（解析 DUNE 闭式解直接适配矩形外形，**无需重训 DUNE 模型**）。
- **`config.yaml`**（参考 `robots/sw01/neupan/config.yaml`）：
  - `topic.scan: "/scan_360"`、`topic.odom: "/odin1/odometry"`、`topic.cmd_vel: "/cmd_vel"`。
  - 开启走廊自适应避障距离：**`adaptive_d_max.enable: true`**（设置 `min: 0.08`、`max: 0.25`、`safety_margin: 0.05`，防止窄管廊规划无解）。
  - 开启窄道旋转净空门控与走廊保护：**`stuck_escape.rotate_gate_enable: true`**、`rotate_clearance_m`、`corridor_guard_enable: true`、`strafe_enable: true`（利用 A2 横移能力辅助窄道脱困），并限制 `back_speed` 与 `duration_sec` 防止通道内往复倒车死锁。

---

### 5.3 `inspection_hook`（Python 巡检业务钩子，依据 `mission_manager_node.cpp` 核对）

实查 `mission_manager_node.cpp` 确认：`mission_manager` 对外接口位于 `/waypoint_manager/*`，到达航点并完成可选对齐（`ALIGNING`）后自动进入 `DWELLING` 状态倒计时并发布状态话题，**不会主动调用外部业务服务**。

- **输入来源**：
  - 订阅 `/waypoint_manager/status`（`nav_interfaces/msg/MissionStatus`：`state`, `mission_id`, `current_waypoint_idx`, `total_waypoints`, `dwell_remaining_sec`）
  - 订阅 `/waypoint_manager/mission_feedback`（`nav_interfaces/msg/MissionEvent`：`event`, `waypoint_idx`, `waypoint_name`, `timestamp`, `message`）
- **Phase 1 逻辑（Mock，定长停留模式）**：
  1. 任务通过 `/waypoint_manager/start_mission`（`nav_interfaces/srv/StartMission`）或 Web 控制台下发时，为需巡检航点设置 `Waypoint.dwell_sec`（例如 `2.0 s`）。
  2. `mock_inspection_node.py` 检测到状态初次切入 `DWELLING`（同一 `mission_id + current_waypoint_idx` 去重）时，打印到达航点编号、名称、时间戳与模拟巡检日志；倒计时结束后 `mission_manager` 自动推进下一航点。
- **Phase 2 扩展路径（变长载荷异步控制）**：
  - 当后期接入云台抓拍/气体采样耗时超过固定 `dwell_sec` 时，进入 `DWELLING` 后调用 **`/waypoint_manager/pause`**（`std_srvs/srv/Trigger`，已在源码确认支持 `DWELLING` 状态暂停）→ 执行「云台转预置位 → 双光抓拍 → 读取气体浓度 → 本地落盘缓存」→ 完成后调用 **`/waypoint_manager/resume`** 恢复并前往下一航点。

### 5.3.1 松灵 PiPER 机械臂控制子系统（`piper` + `a2_arm_bridge` + `web_console`）

- **实机机型与固件实测记录（PC3 `can_piper`）**：
  - 实测接入型号：**`Piper_X_MC`（PiPER X）**，硬件 `H-V1.2-1`，固件 **`S-V1.9-1`**，总线电压 `23.0 V`（`low_spd` `vol=230`），反馈帧率 `200 Hz`（总 CAN 帧率约 `2320 fps`）；已完成 PC3 容器下实机上使能/去使能、定姿暂停、折叠收拢与预设位置、XYZ ± 点动、关节微调及夹爪开合动作联调。
  - 按实机 `0x473` 固件查询对齐 `arm_params.yaml` 与 `arm_logic.py` 关节软限位：J1 `[-150°, 150°]`（`±2.618 rad`）、J2 `[0°, 180°]`（`0..3.141 rad`）、J3 `[-170°, 0°]`（`-2.967..0 rad`）、**J4/J5 `[-89°, 89°]`（`±1.553 rad`）**、**J6 `[-170°, 170°]`（`±2.967 rad`）**。
  - 实操提示：`piper_ctrl_single_node` 执行 `enable_srv` 上使能时会同步触发一次 `GripperCtrl(0, ...)` 使能夹爪，点击「上使能」前请确保夹爪未夹持负载；点击「失能」前请先执行「折叠收拢」并人工轻托防坠落。
- **宿主机 CAN 驱动与网卡隔离（PC3）**：
  - Jetson L4T `5.15.185-tegra` 原生未编译 `gs_usb` 驱动，而板载 `mttcan` 占用 `can0`。通过 `scripts/install_piper_can.sh` 为 USB-to-CAN 适配器（`1d50:606f`）离线构建/持久化加载 `gs_usb.ko`（`/lib/modules/5.15.185-tegra/updates/drivers/net/can/usb/gs_usb.ko`、`modules-load.d/gs_usb.conf`），并经 `/etc/udev/rules.d/99-piper-can.rules` 固定映射为 SocketCAN 接口 **`can_piper`**（`1000000 bps`、`restart-ms 100`、关闭 USB autosuspend）。
  - 容器镜像 `docker/a2/Dockerfile.a2` 预装 `can-utils`、`ethtool`、`python-can` 与 `piper_sdk`（严格维持 `numpy<2`、`scipy<1.13`）。
- **ROS 2 Jazzy 最小 vendoring 与关键修复（`piper_msgs` / `piper`）**：
  - `piper_ctrl_single_node` 以独立命名空间 `/piper` 运行，避免占用意图不明的全局 `/joint_states`。
  - 补丁 `exit_on_can_loss`（默认 `False`）：当机械臂尚未上电或总线无 CAN 帧时保持优雅等待，不再自杀退出；并修复 `pos_callback` 中 `gripper` 先判断上限再乘 `1e6` 导致的夹爪截断 Bug。
  - 逐帧日志降级：`pos_callback`（每条 `PosCmd` 10 行）与 `joint_callback`（每条 `JointState` 逐关节 + `vel_all`）原以 INFO 输出，机械臂运动时 `arm.log` 约以 `2.7 MB/min` 增长；现降为 DEBUG（默认不输出），启动、使能等事件日志保持 INFO。`verify_a2.sh` 静态检查这两个回调内不得出现 INFO 及以上的日志。
- **`a2_arm_bridge` 安全契约与接口**：
  - 严格默认 `auto_enable: false` 与平滑速度插值（`50 Hz` 控制循环，工作空间与单步 XYZ / 关节偏移双重限幅）；
  - 订阅 `/emergency_stop`（`Bool`）：触发急停时**立即以当前关节反馈覆盖目标保持定姿（防无抱闸关节坠落）**而非盲目断使能；`ons2_a2_stop.sh` 先发 `SIGINT` 触发 `freeze_on_shutdown()`；
  - 对外接口（FastDDS `ROS_DOMAIN_ID=98`）：
    - Pub `/a2/arm/state`（`std_msgs/String`，JSON 状态：连线/使能/忙碌/急停/关节角/夹爪开度/末端 XYZ/预设位列表（含各预设位已记录的 `joints_deg` / `gripper_mm`）/当前按住点动的关节与方向（`jog_joint_hold`）或末端坐标轴与方向（`jog_xyz_hold`），无按住时为 `null`））
    - Sub `/a2/arm/command`（`std_msgs/String`，JSON 命令：`preset`、`save_preset`、`jog_xyz`、`jog_joint`、`jog_joint_hold`、`jog_xyz_hold`、`gripper`、`stop`）
    - Srv `/a2/arm/enable`（`std_srvs/SetBool`）、`/a2/arm/stop`（`std_srvs/Trigger`）
- **预设位示教与现场存储（`save_preset`）**：
  - `stow` / `ready` / `zero` 的默认姿态在 `config/arm_params.yaml` 的 `presets_json`；Web 控制台「设为当前姿态」下发 `{"action": "save_preset", "preset": "<name>"}`，桥接节点把当前 `J1`–`J6` 关节反馈与夹爪开度写入该预设位并立即生效（之后执行 `preset` 即运动到新姿态）。
  - 安全门控：要求机械臂在线、已使能、未处于急停锁定且未在运动；反馈超出关节软限位或夹爪量程时按限位截断（关节被截断时在回执中注明）。
  - 现场存储：节点参数 `presets_file`（Launch 参数，由 `ons2_a2.sh` 传入 `${REPO_ROOT}/robots/a2/arm_presets.yaml`；`--sim-arm` 时不传，避免把仿真姿态落盘）指向机器人本地 YAML。`preset_store.py` 以临时文件 + `os.replace` 原子写入，只保存示教过的预设位，启动时按 `name` 覆盖默认值（顺序与按钮文字仍跟随默认配置）。该文件属于现场独占资产，`deploy_to_a2.sh` 的 rsync 已排除；删除即恢复默认值。写盘失败不影响本次生效，仅在回执中提示「重启后失效」。
- **按住连续点动（`jog_joint_hold` / `jog_xyz_hold`）**：
  - 交互：Web 控制台按住 `J1`–`J6` 的 `+` / `-` 按钮或末端 `X` / `Y` / `Z` 的 `+` / `-` 按钮超过 `250 ms` 即持续运动、松开即停；短按仍是单击走一个步长（关节 `2°/5°/10°`，末端 `1/3/5 cm`）。页面按下后每 `100 ms` 重发一次保活 `{"action": "jog_joint_hold", "joint": <0..5>, "dir": <1|-1>, "hold": true, "press_id": <递增整数>}` 或 `{"action": "jog_xyz_hold", "axis": <0|1|2>, "dir": <1|-1>, "hold": true, "press_id": <递增整数>}`，松开时补发 `hold: false`。运动由桥接节点自己推进，不依赖命令到达的节奏。
  - 安全门控：与单击点动相同，要求机械臂在线、已使能、未处于急停锁定，且已收到关节反馈（末端按住另需末端位姿反馈）；新按住从当前反馈位置起步并接管其它运动。同一时刻只允许一个按住点动（关节与末端互斥），期间拒绝 `preset` / `jog_joint` / `jog_xyz` / `save_preset` 与其它按住点动（夹爪不受限）。`stop`、急停、去使能、反馈超时都会立即结束按住；`hold: false`（松开）不受使能与急停状态限制，总会被处理。
  - 速度：未带速度时关节取 `max_joint_speed_rad_s`（`0.45 rad/s`）、末端取 `max_xyz_speed_m_s`（`0.12 m/s`），带了也按对应上限截断。
  - 自动结束（结束后就地保持，并把原因写入状态回执）：① **保活超时** `jog_hold_timeout_sec`（默认 `0.3 s`）——页面关闭、断网或脚本异常时最多再走「速度 × `0.3 s`」；② **到达限位**——关节到达软限位，或末端到达**运动方向上**的工作空间边界；③ **跟随偏差**——关节超过 `jog_hold_max_tracking_error_rad`（默认 `0.10 rad`）、末端超过 `jog_hold_max_tracking_error_m`（默认 `0.05 m`），即被卡阻或不可达而不再跟随时，把指令拉回当前反馈位置，脱困后不会突跳。
  - 末端按住的边界处理：只限制运动方向前方的那一条边界；末端已在边界上或之外还继续往外按时立即结束，且不下发任何位移（不回跳到边界上）；在工作空间之外只能往里走；未点动的坐标轴和姿态保持原位，不会被拉到工作空间盒子上。
  - 乱序保护（`press_id`，关节与末端分别计数）：① 仅保活超时结束时按压不算结束，保活恢复后可继续；② 限位/工作空间边界/跟随偏差结束时该次按压标记为已结束，其后续保活被忽略且不覆盖结束原因（按钮仍被按住也不会反复撞限位或障碍）；③ 旧按压迟到的松开或保活不会误停或重启新一轮按压；④ 另一种类迟到的松开（例如另一台浏览器被拒绝后松开）不会停掉正在进行的按住。
- **Web 控制台交互（`web_console` `:18090`）**：
  - 后端新增 `web_console/arm.py`（`ArmController`）与 `POST /api/arm/enable`、`POST /api/arm/stop`、`POST /api/arm/command`，状态同步合入 `GET /api/state`（`arm` 字段）；
  - 前端 `#armCard` 仅提供人工操控按钮：**上使能 / 去使能（带防坠落确认） / 定姿暂停 / 折叠收拢与预设位置（`stow` / `ready` / `zero`） / 末端 XYZ ± 点动（`1/3/5 cm`，按住持续运动、松开即停） / `J1`–`J6` 关节微调（`2°/5°/10°`，按住持续运动、松开即停） / 夹爪张开与闭合**，以及每个预设位下的 **「设为当前姿态」**（显示该预设位已记录的关节角与夹爪开度；确认框对比当前姿态与原记录，「折叠收拢」额外给出防坠落提醒；提交后轮询 `/a2/arm/state` 的 `last_cmd_id` 并以桥接回执提示结果），保持与 `inspection_hook` 解耦，未带 `--with-arm` 启动时不影响底盘与其它机型操作。

---

### 5.4 启动编排设计（复用 ONS2 标准架构）

1. **建图与遥控联调**：
   - 终端/窗口 1：启动 `ros2 launch odin_ros_driver odin1_ros2.launch.py`（`control_command.yaml` 设 `custom_map_mode: 1`）。
   - 终端/窗口 2：启动 `ros2 launch a2_cmd_vel_bridge a2_control.launch.py` 与 `foxglove_bridge`（`:8765`）。
   - 终端/窗口 3：启动 `pointcloud_saver` 录制点云并经 `scripts/map_processing/pcd_to_pgm.py` 生成 2D 栅格图（`.pgm` + `.yaml`），通过 `ros2_ws/src/odin_ros_driver/set_param.sh save_map 1` 保存重定位地图（`.bin`）。
2. **自主导航与巡检（`scripts/ons2_a2.sh`，参考 `scripts/ons2_sw01.sh`）**：
   - 复用 `scripts/lib/ons2_lib.sh` 的 tmux 编排与门控检查（Gate 1 驱动就绪、Gate 2 重定位成功）：
     - 窗口 `odin`：`odin1_ros2.launch.py`（`custom_map_mode: 2` 重定位模式；若容器/主机无 `rviz2` 或 `DISPLAY` 则自动回退为 `ros2 run odin_ros_driver host_sdk_sample`）
     - 窗口 `map_server`：`nav2_map_server` 发布 `/map`
     - 窗口 `a2`：`ros2 launch ons2_bringup bringup.launch.py profile:=robots/a2/robot.yaml ...`（自动拉起静态 TF、`odin_cloud_temporal_filter`、`pc_to_scan`、`sliding_map_node`、`map_planner_node`、`neupan_action_node.py` 与 `a2_control.launch.py`）
     - 窗口 `mission`：`mission_manager.launch.py`
     - 窗口 `atomic` / `waypoint` / `inspection`：`atomic_move.launch.py`、`waypoint_goal_bridge.py`、`mock_inspection_node.py`
     - 窗口 `rosbridge` / `foxglove` / `web_console`：`:9090`、`:8765` 与 `web_console/run.py`（`:18090`）
3. **上位机一键启动（`scripts/ons2_a2_web.sh`）**：
   - 在 PC3 宿主机执行时自动 `docker exec` 进入容器再执行自身，子命令 `start`（默认）/ `status` / `attach` / `stop`；`stop` 委托 `scripts/ons2_a2_stop.sh`。
   - `start` 默认委托 `scripts/ons2_a2.sh --mapping --with-web --with-arm`（真实 ODIN1 + 底盘桥 + PiPER 机械臂桥 + Web 控制台 + Foxglove，不改 RGB/DTOF 开关，相机画面由上位机「开启相机」按钮控制），等待 `:18090` 就绪后打印访问地址与安全提示（启动不会行走底盘、也不会使能机械臂）。
   - `--mock-odin` 改用模拟雷达，`--no-arm` 不启机械臂，`--no-rgb` / `--with-rgb` 及其余参数原样透传；`--dry-run` 在进入容器前处理，只打印最终传给 `ons2_a2.sh` 的参数，无任何副作用（`verify_a2.sh` 以此校验默认行为）。

---

## 6. 关键基础配置与容器模板

### 6.1 `docker/a2/docker-compose.a2.yml`（统一本机开发与 PC3 ARM64 部署环境）
```yaml
services:
  ons2_a2:
    build:
      context: ../..
      dockerfile: docker/a2/Dockerfile.a2
      args:
        BASE_IMAGE: ${A2_BASE_IMAGE:-ros:jazzy-ros-base-noble}
        SDK_SOURCE: ${A2_SDK_SOURCE:-local}
      additional_contexts:
        unitree_sdk2_src: ../../../unitree_sdk2
    # PC3 defaults to arm64; on x86_64 dev host set A2_IMAGE_ARCH=amd64
    image: ons2-a2:jazzy-${A2_IMAGE_ARCH:-arm64}
    container_name: ons2_a2_runtime
    network_mode: host
    privileged: true
    ipc: host
    init: true
    restart: unless-stopped
    environment:
      - ROS_DOMAIN_ID=98
      - RMW_IMPLEMENTATION=rmw_fastrtps_cpp
      - ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
      - UNITREE_SDK2_ROOT=/opt/unitree_robotics
      - PYTHONPATH=/ws/Odin-Nav-Stack2/scripts/lib:/ws/Odin-Nav-Stack2/NeuPAN:/ws/Odin-Nav-Stack2
      # 铁律：严禁全局设置 CYCLONEDDS_URI，避免与 a2_cmd_vel_bridge 内的 unitree_sdk2 冲突
    volumes:
      - ../../:/ws/Odin-Nav-Stack2
      - /dev/bus/usb:/dev/bus/usb
    working_dir: /ws/Odin-Nav-Stack2
    command: tail -f /dev/null
```

### 6.2 `robots/a2/robot.yaml` 中 `bridge` 配置片段示例
```yaml
bridge:
  common:
    cmd_vel_topic: /cmd_vel
    max_linear_vel: 0.60
    max_angular_vel: 0.50
    cmd_vel_timeout: 0.40
  ros2:
    package: a2_cmd_vel_bridge
    launch: a2_control.launch.py
    cmd_vel_topic: /cmd_vel
  native:
    # "auto" scans 192.168.123.0/24 (matches br0=192.168.123.164 on PC3); override in robot_calibration.yaml if needed
    network_interface: auto
    control_rate: 50.0
    deadzone: 0.02
    min_vx: -0.30
    max_vy: 0.30
    stand_on_start: false
    simulation_mode: false
    publish_state: true
    climb_gait_id: 5
    default_gait_id: 3
```

---

## 7. 本机开发、部署流程与分阶段联调验证计划

### 7.1 本机开发 → 多台 A2 机器狗一键部署工作流

#### 0. 现场工程师拉取与上机标准清单（速查：GitHub 主仓 / Gitee 国内镜像）
- **主仓库（GitHub）**：`https://github.com/liuzhaoming5954/unitree-a2-odin-nav`（默认分支 `feat/unitree-a2`，基线标签 `unitree-a2-v1.5`，完整设计与规范文档归档在 `docs` 分支及 Release 附件）。
- **国内现场镜像（Gitee）**：`https://gitee.com/yangrui7520/unitree-a2-odin-nav`（`feat/unitree-a2` 分支已叠加 `693da0c` 将全部子模块与依赖指向 Gitee，国内现场无需连 GitHub）。
- **步骤 1：在现场工程师笔记本 / 运维工作站（部署端）拉取标准工程目录**（不要直接拉到每台机器狗 PC3 上，以免混入 `.git/` 凭据或与现场标定/地图冲突；仅初始化必需的 `odin_ros_driver` ROS 2 子模块与同级官方 `unitree_sdk2`，无需全量递归 `yolov5` / `odin_rtk_fusion`）：
  ```bash
  # [方式 A] 国内现场推荐（全部走 Gitee，无需访问 GitHub）
  git clone https://gitee.com/yangrui7520/unitree-a2-odin-nav.git Odin-Nav-Stack2
  git -C Odin-Nav-Stack2 submodule update --init --depth 1 ros2_ws/src/odin_ros_driver
  git clone --depth 1 https://gitee.com/yangrui7520/unitree_sdk2.git unitree_sdk2

  # [方式 B] GitHub 上游主仓
  # git clone https://github.com/liuzhaoming5954/unitree-a2-odin-nav.git Odin-Nav-Stack2
  # git -C Odin-Nav-Stack2 submodule update --init --depth 1 ros2_ws/src/odin_ros_driver
  # git clone --depth 1 https://github.com/unitreerobotics/unitree_sdk2.git unitree_sdk2
  ```
- **步骤 2：一键纳管、初始化新机器狗 PC3 并自检**（建议先执行 `ssh-copy-id unitree@<DOG_IP>` 配置免密登录；ODIN1 采用带锁紧螺丝 USB 3.0 线接入 PC3；若搭载 PiPER 机械臂再追加 `--with-can`，**不加方括号**）：
  ```bash
  cd Odin-Nav-Stack2
  # A) PC3 可联网拉取基础镜像时：
  ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap          # 仅底盘与导航
  # ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap --with-can  # 含 PiPER 机械臂

  # B) PC3 无外网 / 离线批量复制（需先按下方 §7.1.1-B 导入源狗镜像 ons2-a2:jazzy-arm64）：
  # ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --init-calib --build-all
  ```
- **步骤 3：远程 ODIN1 建图采集、回传与推送现场地图资产**：
  ```bash
  # 3A) 一键控制远端机器狗用 ODIN1 建图并回传原始 .olx 工程到本机 ../a2_maps/<MAP_NAME>/（推荐，供 XAI/MindCloud 后处理）
  ./scripts/a2_map.sh unitree@<DOG_IP> --name <MAP_NAME>
  # 若需分步操作（适合超长管廊防 SSH 断开）：
  # ./scripts/a2_map.sh start unitree@<DOG_IP> --name <MAP_NAME>     # 远端配置 recorddata=1 并开启 Web(:18090)
  # ./scripts/a2_map.sh finish unitree@<DOG_IP>                       # 优雅 SIGINT 落盘、恢复 recorddata=0 并回传
  # ./scripts/a2_map.sh pull unitree@<DOG_IP> --name <MAP_NAME>       # 仅补拉或重传最新数据
  # XAI (https://mindcloudx.ai/) 或 MindCloud Studio 下载 .pcd + .bin 后一键转栅格并推回机器狗：
  # ./scripts/a2_map.sh convert --pcd <MAP_NAME>.pcd --bin <MAP_NAME>.bin --name <MAP_NAME> --target unitree@<DOG_IP> --push

  # 3B) 备选（仅小型场景直出，无需 XAI/MindCloud）：机载在线积累点云 + /odin1/save_map 并回传 .bin/.pcd/.pgm/.yaml：
  # ./scripts/a2_map.sh unitree@<DOG_IP> --mode online --name <MAP_NAME>

  # 3C) 已有本机地图三件套时直接下发至目标 PC3：
  ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --skip-code --push-map <本地地图前缀> --map-name <MAP_NAME>
  ```
- **步骤 4：上机启动控制服务与 Web 控制台（机械臂单测 / 底盘遥控 / 自主巡检）与安全停机**（默认 `stand_on_start: false`、`auto_enable: false`；涉及底盘运动前先用宇树物理遥控器让机器狗站立且保持周围净空）：
  ```bash
  # 预检与清场（切换模式前执行；如已登录 PC3 本机可去掉外层 ssh）
  ssh unitree@<DOG_IP> 'candump -n 10 can_piper'   # 仅接通 PiPER 且已上电时执行：确认 CAN 报文正常输出
  ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2_stop.sh"'
  # 若提示容器 ons2_a2_runtime 未运行，先拉起容器：
  # ssh unitree@<DOG_IP> 'cd ~/Odin-Nav-Stack2 && A2_IMAGE_ARCH=arm64 docker compose -f docker/a2/docker-compose.a2.yml up -d --no-build'

  # 4A) 仅启动 PiPER 机械臂 + Web 控制台（不启底盘与 ODIN1，首次单测机械臂推荐）：
  ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "
    source /opt/ros/jazzy/setup.bash && \
    source /ws/Odin-Nav-Stack2/ros2_ws/install/setup.bash && \
    export ROS_DOMAIN_ID=98 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && \
    unset CYCLONEDDS_URI && \
    export PYTHONPATH=/ws/Odin-Nav-Stack2/scripts/lib:/ws/Odin-Nav-Stack2/NeuPAN:/ws/Odin-Nav-Stack2:\${PYTHONPATH:-} && \
    cd /ws/Odin-Nav-Stack2 && \
    mkdir -p ~/a2_logs && \
    tmux new-session -d -s ons2_a2 '\''ros2 launch a2_arm_bridge a2_arm.launch.py 2>&1 | tee ~/a2_logs/arm.log'\'' && \
    tmux new-window -t ons2_a2 -n web '\''python3 -m web_console.run --port 18090 2>&1 | tee ~/a2_logs/web_console.log'\''
  "'
  # 核查日志：ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "tail -n 20 ~/a2_logs/arm.log ~/a2_logs/web_console.log"'
  # 打开 http://<DOG_IP>:18090 ->「PiPER 机械臂控制」卡片 -> 确认净空后点击「上使能」-> 小步长测试「关节微调 (J1–J6)」（短按走一个步长，按住持续运动、松开即停，断网约 `0.3 s` 后自动停）「末端 XYZ 点动」（同样短按步进、按住持续运动）「折叠收拢」「夹爪张开/闭合」；需要标定预设位时摆好姿态并停稳后点该预设位下的「设为当前姿态」；去使能前请先「折叠收拢」或做好支撑

  # 4B) 底盘遥控 / 建图模式 + Web 控制台（若暂未接 ODIN1 可把 --no-rgb 改为 --mock-odin；同时联调 PiPER 机械臂时在 --no-rgb 后追加 --with-arm，不写方括号）：
  ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "
    cd /ws/Odin-Nav-Stack2 && \
    bash scripts/ons2_a2.sh --mapping --no-rgb && \
    tmux new-window -t ons2_a2 -n web \"source /opt/ros/jazzy/setup.bash && source /ws/Odin-Nav-Stack2/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=98 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset CYCLONEDDS_URI && export PYTHONPATH=/ws/Odin-Nav-Stack2/scripts/lib:/ws/Odin-Nav-Stack2/NeuPAN:/ws/Odin-Nav-Stack2:\\\${PYTHONPATH:-} && cd /ws/Odin-Nav-Stack2 && python3 -m web_console.run --port 18090 2>&1 | tee ~/a2_logs/web_console.log\"
  "'
  # 打开 http://<DOG_IP>:18090 -> 点击「开启人工接管」-> 低速点动 W/S/A/D/Q/E 验证方向与 0.4s 看门狗停稳

  # 4C) 启动完整自主巡检导航 + Web 控制台（关闭 RGB/DTOF 降载；接机械臂时追加 --with-arm）：
  # ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2.sh --map=<MAP_NAME> --no-rgb --with-web"'

  # 4D) 安全停机（发送 SIGINT 触发底盘 StopMove 与机械臂定姿冻结，并清理后台节点）
  ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2_stop.sh"'

  # 4E) 一键启动（在 PC3 宿主机执行，自动进入容器；默认 = 真实 ODIN1 + 底盘桥 + PiPER 机械臂桥 + Web 控制台 + Foxglove，不改图像开关）：
  ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh start --dry-run'   # 只打印将执行的参数，不启动任何进程
  ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh start'             # 启动并等待 :18090 就绪
  ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh status'            # 查看会话窗口、端口与日志
  ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh stop'               # 等价于 4D
  # 未接 ODIN1 追加 --mock-odin；不接机械臂追加 --no-arm；需要降负载追加 --no-rgb
  ```

#### 1. 新机器狗从零上线详细步骤与机制说明
1. **硬件连线检查（新狗上电前确认）**：
   - **ODIN1 连线**：务必采用**带锁紧螺丝的 USB 3.0 Type-C 线缆**接入 PC3 USB 3.0 口并固定线束应力（防止行走震动触发 USB 总线 `-EPROTO` / Reset 掉线）；上电后 `lsusb` 应可见 `2207:0019`，`lsusb -t` 速率应为 `5000M`。
   - **PiPER USB-CAN（如选配机械臂）**：USB-to-CAN 适配器（`1d50:606f`）插入 PC3，配合 `--with-can` 持久化加载 `gs_usb.ko` 并映射为 `can_piper`（`1 Mbps`），不干扰板载 `can0`。
   - **内网通信**：确认 PC3 `br0`（`192.168.123.164/24`）在线且与 PC1（`192.168.123.161`）互通；记录该机器狗的维护 IP（如 `unitree@<DOG_IP>`，默认 #1 为 `192.168.1.4`）。
2. **宿主机初始化 + 容器运行 + 全量编译 + 自检**：
   - **A. PC3 可联网拉取镜像（在线默认流程）**：先执行 `ssh-copy-id unitree@<DOG_IP>` 配好免密登录，然后在笔记本部署端执行（接 PiPER 机械臂时直接追加 `--with-can`，**不要写方括号**）：
     ```bash
     cd Odin-Nav-Stack2
     ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap
     # 若搭载 PiPER 机械臂：./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap --with-can
     ```
   - `--setup-host` 自动在远端安装 `docker` 与 Compose v2、初始化默认镜像源（若不存在 `/etc/docker/daemon.json`）、将登录用户加入 `docker` 组，并执行 `sudo bash scripts/install_odin_udev.sh` 持久化写入 `/etc/udev/rules.d/99-odin-usb.rules`（禁用 ODIN1 `2207:0019` 及实测父级 Hub 如 `0bda:0411` 的 `power/control` 自动挂起）与 `/etc/tmpfiles.d/odin-usb.conf`（`usbfs_memory_mb=128`）；若加 `--with-can`，同步调用 `sudo bash scripts/install_piper_can.sh` 固化 `gs_usb.ko` 与 `/etc/udev/rules.d/99-piper-can.rules`（`can_piper`）。
   - `--bootstrap` 自动初始化 `customer_file/`、`ros2_ws/src/map_planner/maps/` 与首版 `robots/a2/robot_calibration.yaml`（从 `.example` 拷贝，绝不覆盖既有标定文件），自动识别目标架构构建并启动带 `init: true` 僵尸进程回收的 `ons2_a2_runtime` 容器，完成 ROS 2 全量编译（`--packages-skip sw01_ros_control`），并在容器内执行包前缀、`ldd` 缺库检查、Python 依赖检查（含 `can`、`piper_sdk`）及 `colcon test --packages-select a2_cmd_vel_bridge inspection_hook a2_arm_bridge` 自检。如拉取基础镜像受限，可附加 `--base-image <MIRROR_IMAGE>`；接入 PiPER 机械臂时可追加 `--with-can`。
     - **常见联网构建排障（`proxyconnect tcp: dial tcp 127.0.0.1:7897: connect: connection refused`）**：目标 PC3 上残留了未运行的 Clash/代理配置。用 `ssh -t unitree@<DOG_IP>` 检查 `/etc/systemd/system/docker.service.d/`、`~/.docker/config.json` 与 `/etc/docker/daemon.json` 中的 `7897` 代理条目并清理后 `sudo systemctl daemon-reload && sudo systemctl restart docker` 即可，或直接改用下方「B. 无外网离线镜像复用」。
   - **B. 无外网现场批量上线：从已有 PC3 离线导出/导入镜像复用（`--init-calib --build-all`）**：
     1. 在已部署好的源机器狗（如 `192.168.1.4`）上确认容器内后装 Python 依赖已固化到镜像后导出（同一局域网可先拷到笔记本 `/tmp`，或经 U 盘传输）：
        ```bash
        ssh unitree@192.168.1.4 '
          if ! docker run --rm ons2-a2:jazzy-arm64 python3 -c "import can, piper_sdk" >/dev/null 2>&1; then
            docker commit ons2_a2_runtime ons2-a2:jazzy-arm64
          fi
          docker save ons2-a2:jazzy-arm64 | gzip > ~/ons2-a2-arm64.tar.gz
        '
        # 若新狗也要接 PiPER 机械臂且完全离线，先把 ~/gs_usb_build/gs_usb.c 拷至新狗的 ~/gs_usb_build/ 与 /root/gs_usb_build/（兼容不同 sudo $HOME）：
        # scp unitree@192.168.1.4:~/gs_usb_build/gs_usb.c /tmp/gs_usb.c && ssh unitree@<DOG_IP> 'mkdir -p ~/gs_usb_build' && scp /tmp/gs_usb.c unitree@<DOG_IP>:~/gs_usb_build/gs_usb.c && ssh -t unitree@<DOG_IP> 'sudo mkdir -p /root/gs_usb_build && sudo cp ~/gs_usb_build/gs_usb.c /root/gs_usb_build/gs_usb.c'
        ```
     2. 在新狗 PC3 上导入镜像并确认标签名严格为 `ons2-a2:jazzy-arm64`：
        ```bash
        ssh -t unitree@<DOG_IP> 'gunzip -c ~/ons2-a2-arm64.tar.gz | sudo docker load && sudo docker images ons2-a2:jazzy-arm64 && rm -f ~/ons2-a2-arm64.tar.gz'
        ```
     3. 在笔记本部署端执行 **`--init-calib --build-all`**（**不要传 `--bootstrap`**，脚本会改走 `docker compose ... up -d --no-build` 并完成新机首次 ROS 2 全量编译与 `26 tests` 自检）：
        ```bash
        ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --init-calib --build-all            # 未接机械臂
        # ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --with-can --init-calib --build-all  # 接有机械臂
        ```
   - **C. 兜底说明（若无现场笔记本、直接在 PC3 本机操作）**：仅在能确保不混淆现场资产时，才直接在 PC3 `~/` 下执行 `git clone`，并**跳过 `deploy_to_a2.sh`**，手动运行 `sudo bash scripts/install_odin_udev.sh`（按需 `install_piper_can.sh`）、`cp -n robots/a2/robot_calibration.yaml.example robots/a2/robot_calibration.yaml`、`A2_IMAGE_ARCH=arm64 docker compose -f docker/a2/docker-compose.a2.yml up -d [--build]` 与容器内 `colcon build --packages-skip sw01_ros_control`。
3. **无机械臂时的纯底盘遥控测试与验证流程（新狗上线首测推荐）**：
   - 先确认 `ssh unitree@<DOG_IP> 'ip -br a | grep 192.168.123 && ping -c 2 -W 1 192.168.123.161'` 互通，并用物理遥控器使机器狗站立，周围留出净空；
   - 按步骤 4B 启动（无 ODIN1 用 `--mapping --mock-odin`，有 ODIN1 用 `--mapping --no-rgb`，并在 `ons2_a2` 会话内附加 `web` 窗口运行 `web_console` `:18090`），检查 `docker exec ons2_a2_runtime tail -n 20 ~/a2_logs/bridge.log` 确认无异常；
   - 浏览器访问 `http://<DOG_IP>:18090`（机械臂卡片呈离线禁用态，不干扰底盘），点击 **「开启人工接管」**，调小速度用 `W/S/A/D/Q/E` 点动确认前进/横移/转向方向与 `0.4 s` 看门狗停稳及物理遥控器优先权，测完执行 `bash scripts/ons2_a2_stop.sh`。
4. **ODIN1 远程建图与数据回传（`scripts/a2_map.sh`）及地图分发**：
   - 严格对应 `docs/map-tutorial/map-tutorial.zh-CN.md` 两条官方路线，远程工程师可在部署端笔记本运行 `./scripts/a2_map.sh` 全程远程操控（所有回传资产默认保存在仓库同级 `../a2_maps/<MAP_NAME>/`，避免污染 Git 工作树）：
     - **`--mode olx`（默认，对应指南 §1B + §2 推荐）**：自动将 PC3 上 `control_command.yaml`（含 `install/` 非软链副本）置为 `custom_map_mode: 1`、`use_host_ros_time: 1`、`recorddata: 1` 并确保 `sendrgb` / `sendrgbcompressed` / `senddtof` / `sendodom` / `sendcloudslam` 开启，拉起 `ons2_a2.sh --mapping --with-web` 后等待 `[Enter]`；收尾时先对 `host_sdk_sample` 发 **`SIGINT`**（触发 `signal_handler` flush `.olx` 与写出 `image/cam_in_ex.txt`）再调用 `ons2_a2_stop.sh` 停机并自动将 **`recorddata` 恢复为 `0`**，随后 `rsync --partial` 回传本次新增 `ros2_ws/src/odin_ros_driver/recorddata/<ts>/` 目录（可选 `--archive` 打包 `.tar.gz`）。拿回数据在 XAI（`https://mindcloudx.ai/`）或 MindCloud Studio 生成 `.pcd` + `.bin` 后，运行 `./scripts/a2_map.sh convert --pcd ... --bin ... --name <NAME> --target unitree@<DOG_IP> --push` 自动转 2D 栅格并推回机器狗。
     - **`--mode online`（备选，对应指南 §6 ROS 2）**：远端同时在 `pcd_saver` 窗口运行 `pointcloud_saver.launch.py`（`target_frame: 'odom'`）并调用 `/pointcloud_saver/{start_recording,stop_recording,save_map}` 与 `/odin1/save_map`，等待日志输出 `"Map transfer completed"`（最长 `130 s`）后用 `scripts/map_processing/pcd_to_pgm.py`（默认 `--lidar-height 0.0 --slice-below 0.30 --slice-above 0.60`，对齐 `robot.yaml`）在 PC3 落位 `<NAME>.{bin,pgm,yaml}` 并把四件套（含 `.pcd`）一并回传本机。
   - 推送已有本地地图集（`.bin` -> `customer_file/`，`.yaml/.pgm` -> `ros2_ws/src/map_planner/maps/`；若使用 `--map-name` 改名，自动同步改写 `.yaml` 中 `image:` 字段）：
     ```bash
     ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --skip-code --push-map <LOCAL_MAP_PREFIX> [--map-name <NAME>]
     ```
   - 若同型号不同机器狗的雷达安装外参或内网网卡名存在细微差异，直接修改远端 `robots/a2/robot_calibration.yaml` 即可（后续 `deploy_to_a2.sh` 会自动排除并永久保留各狗独占标定、地图资产、`recorddata/`、`map/`，同时排除 `calib.yaml` 与 `control_command.yaml.orig`）。

#### 2. 日常本机开发、门禁校验与实机启动
```bash
# [Step A] 本机环境：运行一键门禁脚手架（白名单与 Gitee 防泄露 + 静态红线 + init:true/依赖钉死/排除保护/CLI + ON/OFF 双模式构建单测 + web_console 单测 + Launch 契约校验）
# 可选参数：--quick（仅快速静态+契约+test_arm校验）、--sim-only（仅测 SIMULATION_MODE=ON）
cd /ws/Odin-Nav-Stack2
./scripts/verify_a2.sh

# [Step B] 本机宿主机：增量同步代码与配置至指定 A2 PC3（默认目标 unitree@192.168.1.4）
# 默认在编译后自动执行容器内 runtime 自检（含 nav_interfaces / a2_cmd_vel_bridge / inspection_hook / piper_msgs / piper / a2_arm_bridge）
# 新接入 PiPER USB-CAN 宿主机时追加 --with-can（使用 ssh -t 执行 install_piper_can.sh）
./scripts/deploy_to_a2.sh unitree@<DOG_IP> --build

# [Step C] PC3 容器内：启动建图或巡检闭环
# 支持 --mapping / --with-web / --with-arm / --can-port=can_piper / --sim-arm / --no-rgb / --with-rgb / --mock-odin / --skip-reloc
# --with-arm（非 --sim-arm）时向 a2_arm.launch.py 传入 presets_file:=<仓库根>/robots/a2/arm_presets.yaml，用于保存 Web 控制台示教的预设位
docker exec -it ons2_a2_runtime bash -lc "
  cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2.sh --map=<NAME> --no-rgb --with-web --with-arm
"

# [Step C'] 一键启动遥控/建图模式 + 真实 ODIN1 + PiPER 机械臂 + Web 控制台（在 PC3 宿主机执行，自动进入容器；status / attach / stop 同理）：
# ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh start'

# 如已在 PC3 本机终端仅单测 PiPER 机械臂与 Web 控制台（见上方步骤 4A 远程完整写法，不启底盘/ODIN1）：
# docker exec -d ons2_a2_runtime bash -lc "source /opt/ros/jazzy/setup.bash && source /ws/Odin-Nav-Stack2/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=98 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset CYCLONEDDS_URI && export PYTHONPATH=/ws/Odin-Nav-Stack2/scripts/lib:/ws/Odin-Nav-Stack2/NeuPAN:/ws/Odin-Nav-Stack2:\${PYTHONPATH:-} && cd /ws/Odin-Nav-Stack2 && mkdir -p ~/a2_logs && tmux new-session -d -s ons2_a2 'ros2 launch a2_arm_bridge a2_arm.launch.py 2>&1 | tee ~/a2_logs/arm.log' && tmux new-window -t ons2_a2 -n web 'python3 -m web_console.run --port 18090 2>&1 | tee ~/a2_logs/web_console.log'"
```

#### 3. GitHub 主仓 + Gitee 镜像双仓同步维护（`sync_a2_remotes.sh`）
- **同步原则**：本地开发分支与 `github/feat/unitree-a2` 始终保持干净的上游 URL（不合入 Gitee 镜像改写提交 `693da0c`），以确保 `./scripts/verify_a2.sh` 白名单门禁永远通过；工作区根目录的 `sync_a2_remotes.sh` 会在临时 detached worktree 中自动把新增业务提交合并到 `gitee/feat/unitree-a2` 并同步推送双边 `docs` 分支：
  ```bash
  # 在工作区根目录执行：
  ./sync_a2_remotes.sh --status      # 只读核对 local / github / gitee 状态，并检测 Gitee 侧非镜像新提交
  ./sync_a2_remotes.sh --dry-run     # 预演门禁、临时合并与双边推送（不改远端）
  ./sync_a2_remotes.sh               # 一键校验并双推 feat/unitree-a2、main 与 docs 分支
  ./sync_a2_remotes.sh --full-verify # 推前跑完整双模式编译与单测门禁
  ```
- **若现场同事直接往 Gitee 提交了代码**：先通过 `./sync_a2_remotes.sh --status` 查出对应 commit hash，再用 `git -C Odin-Nav-Stack2 cherry-pick <sha>` 仅回流业务修改（跳过 `693da0c`），跑通 `./scripts/verify_a2.sh` 后再运行 `./sync_a2_remotes.sh`。

### 7.2 分阶段验收标准
| 阶段 | 执行环境与动作 | 通过标准 |
|---|---|---|
| **Stage 0：本机离线仿真** | 本机环境回放实采 ODIN1 管廊 rosbag，运行 `SIMULATION_MODE=ON` 的 `a2_cmd_vel_bridge`、`a2_arm_bridge`、`ons2_bringup` 与 `inspection_hook` | 1. `./scripts/verify_a2.sh` 全门禁通过（`a2_cmd_vel_bridge`、`inspection_hook`、`a2_arm_bridge` 与 `web_console/tests` 0 失败 0 跳过）；<br>2. 回放斜坡段时 `/scan` 无地面误检，下发测试任务后 `mock_inspection_node` 在 `DWELLING` 状态正常触发。 |
| **Stage 1：PC3 驱动与桥接** | 在 PC3 容器内启动 `odin1_ros2.launch.py`、`a2_control.launch.py`、`a2_arm.launch.py` 与 `web_console` | 1. PC3 容器内稳定读取 ODIN1，`can_piper`（`1 Mbps`）就绪且与 `can0` 隔离；未上电时 `piper_single_ctrl` 优雅等待；<br>2. FastDDS（`ROS_DOMAIN_ID=98`）与 `unitree_sdk2`（`br0` / Domain 0）无库冲突，前后/横移/旋转方向与 ROS 右手系一致；<br>3. 停发 `/cmd_vel` 或触发 `/a2/estop` 后底盘 `0.5 s` 内停稳，机械臂就地定姿冻结不坠落，网页端使能/折叠/点动/关节微调与末端 XYZ 点动（短按步进，按住连续运动且松开、断网或到限位/工作空间边界即停，关节与末端按住均已实机通过）/夹爪控制响应正常，机械臂运动时 `arm.log` 无逐帧 INFO 日志（**✅ `#1` 机 `192.168.1.4` ODIN1/PiPER-X 全链路及 `#2` 机 `192.168.1.212` 离线镜像复制部署与无机械臂底盘 Web 遥控均已实机通过**）；<br>4. 网页端「设为当前姿态」示教后预设位立即生效并写入 `robots/a2/arm_presets.yaml`，重启后仍为示教值；删除该文件后恢复默认值。 |
| **Stage 2：短距与斜坡** | PC3 实机录制 30 m（含 1 个上下斜坡）地图（`.bin` + `.pgm/.yaml`），启动 `scripts/ons2_a2.sh` | 1. ODIN1 重定位（Gate 2）无跳变；<br>2. 上坡过程不被 `pc_to_scan` 误检为障碍物；<br>3. 窄道内无反复倒车死锁；实测 Jetson PC3 上 NeuPAN 单步推理耗时接近参考基线（约 30–40 ms）。 |
| **Stage 3：巡检与断网** | Web 控制台（`:18090`）下发 3–5 个含 `dwell_sec` 航点任务，中途断开外部 Wi-Fi（`192.168.1.4`）/ 调试网线 | 1. 到达各航点进入 `DWELLING` 后正常触发 `mock_inspection_node` 日志；<br>2. 断网后 PC3 独立完成剩余航点并自动返航。 |
| **Stage 4：长距验证** | 100 m → 300 m → 1 km 分段建图与重定位测试 | 确认长直管廊纵向漂移可控，PC3（15 GiB 内存 + ARM64 8 核）内存与 CPU 占用稳定。 |
