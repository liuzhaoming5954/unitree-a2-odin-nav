# Unitree A2 管廊自主巡检导航文档与现场部署指南

本分支（`docs`）归档宇树 A2 项目的详细设计与工程规范文档，代码请见默认分支 `feat/unitree-a2` 与标签 `unitree-a2-v1.5`：

- [code_artifact.md](./code_artifact.md)：系统架构、DDS 正交双栈隔离、接口契约与实机部署设计文档（v1.5）
- [AGENTS.md](./AGENTS.md)：仓库目录边界、安全红线、测试门禁与工程开发规范

---

## 现场工程师快速拉取与多机一键部署

### 1. 拉取代码（只需初始化 1 个必需子模块 + 官方 `unitree_sdk2`）

```bash
git clone https://github.com/liuzhaoming5954/unitree-a2-odin-nav.git Odin-Nav-Stack2
git -C Odin-Nav-Stack2 submodule update --init --depth 1 ros2_ws/src/odin_ros_driver
git clone --depth 1 https://github.com/unitreerobotics/unitree_sdk2.git unitree_sdk2
```

### 2. 纳管并初始化一台新机器狗 PC3

确保开发机/部署机已配置免密 SSH 登录 `unitree@<DOG_IP>`，且 ODIN1 采用带锁紧螺丝的 USB 3.0 Type-C 线缆直连 PC3：

```bash
cd Odin-Nav-Stack2
./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap
```

- 如拉取基础 ROS 2 镜像受限，可附加 `--base-image <镜像地址>`。
- `--setup-host` 会自动完成 Docker / Compose v2 安装、默认镜像源配置及 ODIN1 USB 持久化规则（udev 权限、父级 Hub 防自动挂起、`usbfs_memory_mb=128`）。
- `--bootstrap` 会初始化现场目录与首版 `robots/a2/robot_calibration.yaml`（从 `.example` 拷贝，后续同步永不覆盖）、构建启动带 `init: true` 进程回收的 `ons2_a2_runtime` 容器，并自动执行 ROS 2 全量编译、`ldd`、Python 依赖与 `colcon test` 自检。

### 3. 分发地图与实机启动

```bash
# 推送 .bin 到 customer_file/，.yaml/.pgm 到 ros2_ws/src/map_planner/maps/
./scripts/deploy_to_a2.sh unitree@<DOG_IP> --skip-code --push-map <本地地图前缀> --map-name <MAP_NAME>

# 启动巡检导航（关闭 RGB/DTOF 降载 + 开启 Web 控制台 :18090）
ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2.sh --map=<MAP_NAME> --no-rgb --with-web"'

# 安全停机
ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2_stop.sh"'
```
