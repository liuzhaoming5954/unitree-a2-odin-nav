# 宇树 A2 管廊巡检机器人项目工程规则（AGENTS.md）

本文件适用于当前项目工作区根目录及其所有子目录。所有后续开发、重构、测试与部署操作必须严格遵守以下约束。

---

## 1. 仓库与目录边界（不污染上游代码）

### 只读禁止修改区
- `unitree_sdk2/`（官方 SDK 源码与预编译库）
- `Odin-Nav-Stack2/ros_ws/`（ROS 1 工作区）
- `Odin-Nav-Stack2/robots/{go2,go2_sim,sw01,dobot_lumo,_template}/`（其他机型档案与模板）
- `Odin-Nav-Stack2/ros2_ws/src/odin_ros_driver/`（上游子模块）

### A2 专属允许创建与修改区
所有新增源码、配置与脚本必须严格收敛在以下路径：
- `Odin-Nav-Stack2/docker/a2/`（`Dockerfile.a2`、`docker-compose.a2.yml`）
- `Odin-Nav-Stack2/robots/a2/`（`robot.yaml`、`robot_calibration.yaml`、`neupan/config.yaml`、`neupan/planner.yaml`、`arm_presets.yaml`（Web 控制台示教的机械臂预设位，PC3 运行时生成））
- `Odin-Nav-Stack2/ros2_ws/src/a2_cmd_vel_bridge/`
- `Odin-Nav-Stack2/ros2_ws/src/a2_arm_bridge/`
- `Odin-Nav-Stack2/ros2_ws/src/piper_msgs/`（最小 vendoring 自 `agilexrobotics/piper_ros` `humble` 分支的 PiPER 接口包）
- `Odin-Nav-Stack2/ros2_ws/src/piper/`（PiPER SocketCAN 单臂驱动及 Jazzy 兼容补丁）
- `Odin-Nav-Stack2/ros2_ws/src/inspection_hook/`
- `Odin-Nav-Stack2/web_console/`（PC3 上位机控制台与 PiPER 机械臂交互扩展）
- `Odin-Nav-Stack2/scripts/` 下 A2 专属脚本（`ons2_a2.sh`、`ons2_a2_web.sh`、`ons2_a2_stop.sh`、`a2_map.sh`、`deploy_to_a2.sh`、`install_odin_udev.sh`、`install_piper_can.sh`、`verify_a2.sh`）
- 工作区根目录辅助与文档：`sync_a2_remotes.sh`（GitHub + Gitee 双仓同步脚本）、`AGENTS.md`、`code_artifact.md`

### 例外审批与 Git 分支与双仓协同
- 若确实需要修改 `Odin-Nav-Stack2` 公共代码（如扩展 `scripts/lib/robot_profile.py` 或 `ons2_bringup/launch/bringup.launch.py` 以支持传感器俯仰角 `pitch`），必须**先向用户说明原因与影响范围，获批后单独改动**，禁止顺手夹带修改核心包。
- `Odin-Nav-Stack2` 内的所有 A2 改动必须在独立特性分支 **`feat/unitree-a2`** 上进行，保持上游基线可追溯。
- **GitHub + Gitee 双仓隔离同步纪律**：
  - 本机开发分支与 `github` 远程（`liuzhaoming5954/unitree-a2-odin-nav`）的 `feat/unitree-a2` 必须保持上游 URL 纯净，禁止把 Gitee 镜像地址改写提交（如 `693da0c`）或 `gitee.com` URL 合入开发主干；
  - 推送统一在工作区根目录运行 `./sync_a2_remotes.sh`（先校验并推 GitHub，再在临时 detached worktree 合并推送 `gitee` 镜像，同时同步双边 `docs` 分支）；
  - 若现场同事直接在 `gitee` 提交了修复，通过 `./sync_a2_remotes.sh --status` 定位后，仅使用 `git -C Odin-Nav-Stack2 cherry-pick <sha>` 回流纯业务提交，严禁直接执行 `git merge gitee/feat/unitree-a2`。
- 严禁将 `.bag` / `mcap` 录包、地图 `.bin` / `.pgm`、编译产物（`build/`、`install/`、`log/`）或系统凭据提交至源码仓库。

---

## 2. 双机环境、路径与 DDS 隔离约束

- **DDS 正交双栈铁律**：
  - ROS 2 内部栈必须保持 ONS2 原生默认 **FastDDS（`rmw_fastrtps_cpp`）**，固定 `ROS_DOMAIN_ID=98` 与 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。
  - **严禁**在容器、脚本或启动环境中全局设置 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 或 `CYCLONEDDS_URI`，避免与 `unitree_sdk2` 自带 `libddsc.so` / `libddscxx.so` 发生符号冲突或干扰网卡绑定。
  - `unitree_sdk2` 的 CycloneDDS（Domain `0`）仅限封装在 `a2_cmd_vel_bridge` 内部使用，连接 PC1 所在 `192.168.123.0/24` 网段。
  - PiPER 机械臂使用宿主机 `gs_usb.ko` 创建的专用 SocketCAN 网卡 `can_piper`（`1 Mbps`，`1d50:606f`），与 PC3 板载 `can0`（`mttcan`）物理隔离，仅由 `piper_single_ctrl` 访问；`a2_arm_bridge` 与 `web_console` 保持在 FastDDS `ROS_DOMAIN_ID=98` 本机域内。
- **零宿主机路径硬编码**：
  - 所有 Launch、配置文件与脚本禁止硬编码本机或 PC3 的用户名/绝对路径（如 `/home/<user>/...`），统一使用 `ament_index_python`（`get_package_share_directory` / `FindPackageShare`）、相对仓库根路径或容器内固定挂载路径 `/ws/Odin-Nav-Stack2`。
- **现场资产与部署隔离**：
  - PC3 现场实测的传感器外参（`robots/a2/robot_calibration.yaml`）、示教落盘的机械臂预设位（`robots/a2/arm_presets.yaml`）、实机网卡配置、地图数据（`customer_file/`、`ros2_ws/src/map_planner/maps/*.{pgm,yaml}`）以及运行时驱动产物（`ros2_ws/src/odin_ros_driver/config/calib.yaml`、`control_command.yaml.orig`）属于现场独占资产，`scripts/deploy_to_a2.sh` 执行 `rsync` 同步时必须跳过/排除覆盖与删除这些文件。

---

## 3. 严格复用 ONS2 契约

- `robots/a2/robot.yaml` 必须严格遵守 `Odin-Nav-Stack2/docs/architecture/ROBOT_PROFILE.md` schema。
- 底盘桥标量参数必须经 `bridge.{common,native,ros2}` 合并后由 `a2_control.launch.py` 声明并做显式类型转换接收（参考 `sw01_ros_control/launch/sw01_control.launch.py`），禁止在节点内另立平行的独立参数体系绕过 `robot_profile.py`。
- TF 与核心话题对齐 `/odin1/odometry`、`/odin1/cloud_slam`、`odin1_base_link -> base_link`，不得擅自重命名破坏 `ons2_bringup` 链路。
- `inspection_hook` 仅通过订阅 `/waypoint_manager/status`、`mission_feedback` 及调用 `/waypoint_manager/{pause,resume}` 与任务管理器解耦协作，禁止魔改 `mission_manager` 核心状态机。

---

## 4. 运动控制安全与测试门禁

- `a2_cmd_vel_bridge` 必须保持**纯控制逻辑层与硬件 SDK 封装层分离**（`ChassisSdk` 抽象基类 + `UnitreeA2Sdk` 实现）：
  - 必须支持 `-DSIMULATION_MODE=ON` 编译并在无真机 SDK / 网卡环境下运行单元测试。
  - 凡修改速度限幅、死区（`0.02`）、看门狗超时（`0.4 s`）、`/a2/estop` 软件急停、信号退出停机（`StopMove()`）或状态机流转，均须同步补充/更新 `test_a2_bridge.cpp`，确保在本机通过 `./scripts/verify_a2.sh`（或 `colcon test --packages-select a2_cmd_vel_bridge inspection_hook a2_arm_bridge`）全部通过；修改 `web_console` 须通过 `pytest web_console/tests`。
  - 每次变更部署脚本、容器编排或同步脚本后，须通过 `./scripts/verify_a2.sh` 验证 Compose `init: true`、脚本 CLI 参数（含 `ons2_a2_web.sh --dry-run` 与 `a2_map.sh --dry-run` / `convert` 门禁）与现场排除规则、USB/CAN 稳定性目标及 GitHub/Gitee 隔离边界。
- **实机安全红线**：
  - 默认 `stand_on_start: false`，禁止节点启动时自动执行 `StandUp()` 或主动发出非零速度指令。
  - 保持宇树物理遥控器最高优先级；软件急停触发或进程退出时必须显式调用 `StopMove()`。
  - PiPER 机械臂严格保持 `auto_enable: false` 与 `exit_on_can_loss: false`（未上电时优雅等待），`a2_arm_bridge` 内部锁必须可重入（`RLock`）且严禁持锁发布 DDS/阻塞 RPC，急停或 `ons2_a2_stop.sh` SIGINT 时就地定姿冻结而不突然断使能，去使能前须弹出防坠落二次确认，且禁止往 `inspection_hook` 自动注入巡检触发臂动流程。
  - 按住连续点动（`jog_joint_hold` / `jog_xyz_hold`）必须保留保活超时（`jog_hold_timeout_sec`）、跟随偏差保护（`jog_hold_max_tracking_error_rad` / `jog_hold_max_tracking_error_m`）与限位/工作空间边界的自动停止逻辑，`stop`/急停/去使能必须能立即结束按住，松开命令（`hold: false`）不得被使能或急停门控拦截；末端按住只受运动方向上的边界约束，不得把未点动的轴拉回工作空间。
  - PiPER 驱动 `piper_ctrl_single_node` 的逐指令回调（`pos_callback` / `joint_callback`）不得输出 INFO 及以上日志（`verify_a2.sh` 静态检查）。

---

## 5. 代码规范与文档同步

- **编码规范**：
  - C++ 采用 `C++17`（参考 `sw01_ros_control`），开启 `-Wall -Wextra -Wpedantic`，关键类与公共接口提供简洁注释。
  - Python 遵循 PEP 8、清晰函数职责划分与类型标注。
  - 禁止复制粘贴大段重复逻辑，复用公共 helper 与 ONS2 既有工具（如 `scripts/lib/ons2_lib.sh`、`robot_profile.py`）。
- **设计文档同步**：
  - 每完成一个阶段模块，或修改了对外话题、服务、YAML 字段、Launch 参数、Harness 门禁及部署命令时，必须同步更新工作区根目录的 `code_artifact.md`（必要时通过 `./sync_a2_remotes.sh` 同步至双边 `docs` 分支），确保设计与实现始终一致。
