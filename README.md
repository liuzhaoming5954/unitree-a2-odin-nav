# Unitree A2 管廊自主巡检导航 — 现场拉取、双仓同步与部署指南

本分支（`docs`）归档宇树 A2 项目的详细设计、工程规则与现场运维手册；运行代码位于默认分支 `feat/unitree-a2`（基线标签 `unitree-a2-v1.5`，已扩展集成松灵 PiPER / PiPER-X 六轴机械臂 CAN 控制与 Web 控制台）。

- [code_artifact.md](./code_artifact.md)：系统架构、DDS 正交双栈隔离、PiPER 机械臂接口契约与多机部署设计文档（v1.9）
- [AGENTS.md](./AGENTS.md)：仓库目录边界、双仓协同纪律、安全红线与门禁规范

---

## 一、双仓库地址分工

- **GitHub 主仓（开发基准源）**：<https://github.com/liuzhaoming5954/unitree-a2-odin-nav>
- **Gitee 国内镜像（现场快速拉取）**：<https://gitee.com/yangrui7520/unitree-a2-odin-nav>
  - Gitee `feat/unitree-a2` 在 GitHub 代码基础上额外保留一笔镜像适配提交 `693da0c`，将子模块与依赖克隆地址指向 `gitee.com/yangrui7520/*`（含 `odin_ros_driver`、`unitree_sdk2` 等）。

---

## 二、现场工程师标准拉取流程（国内推荐走 Gitee）

只需拉取默认分支 `feat/unitree-a2`、初始化必需的 ROS 2 驱动子模块 `ros2_ws/src/odin_ros_driver`，并同级拉取 `unitree_sdk2`：

```bash
# 方式 A：国内现场（全程 Gitee，无需访问 GitHub）
git clone https://gitee.com/yangrui7520/unitree-a2-odin-nav.git Odin-Nav-Stack2
git -C Odin-Nav-Stack2 submodule update --init --depth 1 ros2_ws/src/odin_ros_driver
git clone --depth 1 https://gitee.com/yangrui7520/unitree_sdk2.git unitree_sdk2

# 方式 B：GitHub 上游主仓
# git clone https://github.com/liuzhaoming5954/unitree-a2-odin-nav.git Odin-Nav-Stack2
# git -C Odin-Nav-Stack2 submodule update --init --depth 1 ros2_ws/src/odin_ros_driver
# git clone --depth 1 https://github.com/unitreerobotics/unitree_sdk2.git unitree_sdk2
```

---

## 三、新机器狗一键初始化、分发地图与启停

1. **硬件与网络检查**：
   - ODIN1 必须采用**带锁紧螺丝的 USB 3.0 Type-C 线缆**接入 PC3 并固定线束应力，`lsusb -t` 为 `5000M`；
   - 如选配 **PiPER / PiPER-X 机械臂**，将 USB-CAN 模块（`1d50:606f`）接入 PC3 并部署 `--with-can`（映射为 `can_piper` @ `1 Mbps`，与 Jetson 板载 `can0` 隔离）；
   - PC3 确认 `br0`（`192.168.123.164/24`）可通 PC1（`192.168.123.161`），并配置免密 SSH 到 `unitree@<DOG_IP>`。
2. **新狗初始化与编译自检**：
   ```bash
   cd Odin-Nav-Stack2
   ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap [--with-can]
   ```
   （如拉取基础 ROS 2 镜像受限可附加 `--base-image <MIRROR_IMAGE>`）
3. **分发地图并启停**（默认 `stand_on_start: false`、`auto_enable: false`，启动前请先用物理遥控器确认机器狗已站立平衡、机械臂周围净空）：
   ```bash
   ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --skip-code --push-map <本地地图前缀> --map-name <MAP_NAME>

   # 启动自主巡检（关闭 RGB/DTOF 降载 + 开启 Web 控制台 https://<DOG_IP>:18090；加 --with-arm 启用机械臂控制）
   ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2.sh --map=<MAP_NAME> --no-rgb --with-web [--with-arm]"'

   # 安全停机（发送 SIGINT 触发底盘 StopMove 与机械臂定姿冻结，并清理节点）
   ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2_stop.sh"'
   ```

---

## 四、研发维护：门禁校验与双仓同步

- **本机门禁 Harness**（在 `Odin-Nav-Stack2/` 下执行）：
  `./scripts/verify_a2.sh`（覆盖仓库白名单、Gitee 防泄露、`init: true`、依赖钉死、现场排除保护、CLI 无副作用、双模式编译单测、`web_console` 单测及 `bringup`/`a2_arm` Launch 契约校验）。
- **双仓同步推送**（在工作区根目录执行 `./sync_a2_remotes.sh`）：
  - `./sync_a2_remotes.sh --status`：只读核对 `local` / `github` / `gitee` 提交差异与 Gitee 端新增提交；
  - `./sync_a2_remotes.sh`：先推 GitHub 纯净主干，再在临时 detached worktree 中将新增提交合并到 `gitee/feat/unitree-a2` 并同步双边 `docs` 分支；
  - 若同事直接在 Gitee 修复了业务代码，只能通过 `git -C Odin-Nav-Stack2 cherry-pick <sha>` 回流，**严禁反向 `git merge gitee/feat/unitree-a2`**。
