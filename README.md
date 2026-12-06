# Unitree A2 管廊自主巡检导航 — 现场工程师拉取与上机指南

本分支（`docs`）归档宇树 A2 项目的详细设计与现场运维手册；运行代码位于默认分支 `feat/unitree-a2` 与基线标签 `unitree-a2-v1.5`。

- [code_artifact.md](./code_artifact.md)：系统架构、DDS 正交双栈隔离、接口契约与多机部署设计文档（v1.6）
- [AGENTS.md](./AGENTS.md)：仓库目录边界、安全红线、测试门禁与工程开发规范

---

## 一、标准拉取流程（部署机 / 开发机）

只需拉取 `unitree-a2-odin-nav` 默认分支（`feat/unitree-a2`）、初始化 1 个必需的 ROS 2 驱动子模块 `ros2_ws/src/odin_ros_driver`，并同级拉取官方 `unitree_sdk2`（无需递归拉取 `yolov5` 或 `odin_rtk_fusion`）：

```bash
git clone https://github.com/liuzhaoming5954/unitree-a2-odin-nav.git Odin-Nav-Stack2
git -C Odin-Nav-Stack2 submodule update --init --depth 1 ros2_ws/src/odin_ros_driver
git clone --depth 1 https://github.com/unitreerobotics/unitree_sdk2.git unitree_sdk2
```

---

## 二、上机前硬件与连接核对

1. **ODIN1 连线**：必须使用**带锁紧螺丝的 USB 3.0 Type-C 线缆**接入 PC3 USB 3.0 口并固定线束应力（防止行走震动触发总线 `-EPROTO` 掉线）；上电后宿主机确认 `lsusb` 可见 `2207:0019`、`lsusb -t` 为 `5000M` 速率。
2. **机内运控网桥**：PC3 上确认 `ip -br a` 显示 `br0`（`192.168.123.164/24`）在线且 `ping -c 1 192.168.123.161`（PC1）互通。
3. **SSH 免密配置**：从部署机向 `unitree@<DOG_IP>` 配置免密登录（`ssh-copy-id unitree@<DOG_IP>`）。

---

## 三、新机器狗一键初始化与部署

```bash
cd Odin-Nav-Stack2

# 1. 新机器狗从零上线（宿主机 Docker/udev + 容器构建 + 全量编译 + 自检）
./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap

# 如拉取 ROS 2 基础镜像受限，可附加镜像地址，例如：
# ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap --base-image <MIRROR_IMAGE>

# 2. 日常仅更新代码后增量同步并编译自检
./scripts/deploy_to_a2.sh unitree@<DOG_IP> --build
```

> 说明：
> - `deploy_to_a2.sh` 会自动保护远端 `robots/a2/robot_calibration.yaml`、`customer_file/`、`ros2_ws/src/map_planner/maps/*.{pgm,yaml}`、`calib.yaml` 与 `control_command.yaml.orig`，不会在同步时误覆盖单狗外参或现场地图。
> - 若不同批次机器狗存在雷达安装外参或网口差异，请修改该机器狗 PC3 上的 `~/Odin-Nav-Stack2/robots/a2/robot_calibration.yaml`。

---

## 四、推送地图与实机启停

```bash
# 1. 推送地图到目标机器狗（.bin -> customer_file/，.yaml/.pgm -> ros2_ws/src/map_planner/maps/）
./scripts/deploy_to_a2.sh unitree@<DOG_IP> --skip-code --push-map <本地地图前缀> --map-name <MAP_NAME>

# 2. 启动巡检导航（安全要求：先用物理遥控器确认狗已站立平衡且通道安全）
ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2.sh --map=<MAP_NAME> --no-rgb --with-web"'

# （可选）建图与遥控模式
ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2.sh --mapping --with-rgb"'

# 3. 安全停机（触发 SIGINT -> StopMove 并清理节点与 tmux 会话）
ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2_stop.sh"'
```

### 常用调试端口与日志
- Web 控制台：`http://<DOG_IP>:18090`
- Rosbridge WebSocket：`9090`
- Foxglove Bridge：`8765`
- 容器内运行日志：`/root/a2_logs/`（`odin.log`、`a2.log`、`mission.log`、`health.log` 等）；进入会话：`docker exec -it ons2_a2_runtime tmux attach -t ons2_a2`
