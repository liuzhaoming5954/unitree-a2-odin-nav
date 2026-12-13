# Unitree A2 管廊自主巡检导航 — 现场拉取、双仓同步与部署指南

本分支（`docs`）归档宇树 A2 项目的详细设计、工程规则与现场运维手册；运行代码位于默认分支 `feat/unitree-a2`（基线标签 `unitree-a2-v1.5`，已扩展集成松灵 PiPER / PiPER-X 六轴机械臂 CAN 控制、预设位示教与 Web 控制台）。

- [code_artifact.md](./code_artifact.md)：系统架构、DDS 正交双栈隔离、PiPER 机械臂接口契约与多机部署设计文档（v1.13）
- [AGENTS.md](./AGENTS.md)：仓库目录边界、双仓协同纪律、安全红线与门禁规范

---

## 一、双仓库地址分工

- **GitHub 主仓（开发基准源）**：<https://github.com/liuzhaoming5954/unitree-a2-odin-nav>
- **Gitee 国内镜像（现场快速拉取）**：<https://gitee.com/yangrui7520/unitree-a2-odin-nav>
  - Gitee `feat/unitree-a2` 在 GitHub 代码基础上额外保留一笔镜像适配提交 `693da0c`，将子模块与依赖克隆地址指向 `gitee.com/yangrui7520/*`（含 `odin_ros_driver`、`unitree_sdk2` 等）。

---

## 二、现场工程师标准拉取流程（在现场工程师笔记本/运维主机拉取）

**不要直接拉在每台机器狗 PC3 上**（避免污染现场标定与地图资产，或留存 `.git/` 凭据）。在工程师自己的部署笔记本上拉取一次默认分支 `feat/unitree-a2`、驱动子模块 `ros2_ws/src/odin_ros_driver` 与同级 `unitree_sdk2`：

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

## 三、新机器狗初始化、离线镜像复用、控制服务与 Web 控制台启停

1. **硬件、免密 SSH 与网络检查**：
   - ODIN1 必须采用**带锁紧螺丝的 USB 3.0 Type-C 线缆**接入 PC3 并固定线束应力，`lsusb -t` 为 `5000M`；
   - 如选配 **PiPER / PiPER-X 机械臂**，将 USB-CAN 模块（`1d50:606f`）接入 PC3（映射为 `can_piper` @ `1 Mbps`，与 Jetson 板载 `can0` 隔离）；
   - 在笔记本先配免密登录并确认 PC3 内网互通：`ssh-copy-id unitree@<DOG_IP>`，确认 `br0`（`192.168.123.164/24`）可 ping 通 `192.168.123.161`。

2. **新狗初始化与编译自检（联网在线 / 无外网离线二选一）**：
   - **方式 A：PC3 可联网在线构建**：
     ```bash
     cd Odin-Nav-Stack2
     ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --bootstrap
     # 若选配 PiPER 机械臂再追加 --with-can（注意不加方括号）；如拉取基础镜像受限可加 --base-image <MIRROR_IMAGE>
     ```
     *(若报 `proxyconnect tcp: dial tcp 127.0.0.1:7897: connect: connection refused`，说明目标 PC3 存在未运行的 Clash 残留代理，用 `ssh -t` 检查 `/etc/systemd/system/docker.service.d/`、`~/.docker/config.json` 与 `/etc/docker/daemon.json` 清理后重启 `docker`，或改用下面方式 B。)*
   - **方式 B：PC3 无外网 / 离线批量复制（推荐从已部署好的源狗导出镜像 `ons2-a2:jazzy-arm64`）**：
     ```bash
     # 1) 在源机器狗（如 192.168.1.4）导出镜像（自动固化容器中后装的 Python 依赖）
     ssh unitree@192.168.1.4 '
       if ! docker run --rm ons2-a2:jazzy-arm64 python3 -c "import can, piper_sdk" >/dev/null 2>&1; then
         docker commit ons2_a2_runtime ons2-a2:jazzy-arm64
       fi
       docker save ons2-a2:jazzy-arm64 | gzip > ~/ons2-a2-arm64.tar.gz
     '
     # (若新狗接 PiPER 机械臂且无外网，一并拷出源机 ~/gs_usb_build/gs_usb.c 至新狗 ~/gs_usb_build/ 与 /root/gs_usb_build/)

     # 2) 将镜像拷至新狗后导入（标签须为 ons2-a2:jazzy-arm64）
     ssh -t unitree@<DOG_IP> 'gunzip -c ~/ons2-a2-arm64.tar.gz | sudo docker load && sudo docker images ons2-a2:jazzy-arm64 && rm -f ~/ons2-a2-arm64.tar.gz'

     # 3) 在笔记本执行离线初始化与全量编译自检（勿传 --bootstrap，改用 --init-calib --build-all）
     cd Odin-Nav-Stack2
     ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --setup-host --init-calib --build-all
     # 接有机械臂再追加 --with-can
     ```

3. **启动控制服务与 Web 控制台（先清场后按场景启动）**（安全原则：`stand_on_start: false`、`auto_enable: false`；涉及底盘运动前先用物理遥控器让狗站立并留出净空）：
   - **先做总线检查与旧会话清理**（如已在 PC3 本机终端，可去掉外层 `ssh unitree@<DOG_IP> '...'`）：
     ```bash
     # 若接了 PiPER 机械臂且已上电，先确认总线有 CAN 反馈帧（看到报文即可 Ctrl+C 或等满 10 帧退出）
     ssh unitree@<DOG_IP> 'candump -n 10 can_piper'

     # 清理可能残留的旧 ons2_a2 会话
     ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2_stop.sh"'
     # 若提示容器未运行，先拉起容器：
     # ssh unitree@<DOG_IP> 'cd ~/Odin-Nav-Stack2 && A2_IMAGE_ARCH=arm64 docker compose -f docker/a2/docker-compose.a2.yml up -d --no-build'
     ```
   - **3A) 仅启动 PiPER 机械臂 + Web 控制台**（不启底盘与 ODIN1，首次单测机械臂推荐）：
     ```bash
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
     # 查验启动日志：
     ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "tail -n 20 ~/a2_logs/arm.log ~/a2_logs/web_console.log"'
     ```
     浏览器打开 `http://<DOG_IP>:18090` → **「PiPER 机械臂控制」** 卡片：确认周边净空后点击 **「上使能」**，先选小步长测试 **「关节微调 (J1–J6)」**（`2°/5°/10°`；按住可持续运动、松开即停，断网约 `0.3 s` 后自动停）、**「末端 XYZ 点动」**（`1/3/5 cm`；同样按住可持续运动、松开即停）、**「折叠收拢」** / **「作业预备位」** / **「回零位」** 与 **「夹爪张开」** / **「夹爪闭合」**；异常随时点 **「定姿暂停」**；**「失能」** 会弹出防坠落二次确认，请先 **「折叠收拢」** 或手扶支撑后再确认。
     需要标定预设位时：把机械臂摆到目标姿态并停稳，点该预设位下的 **「设为当前姿态」**，确认后立即生效（记录当前 6 个关节角与夹爪开度）。3A 的启动命令未传 `presets_file`，示教结果重启后失效；需要落盘请改用 3C 一键启动，或在 3A 的 `ros2 launch a2_arm_bridge a2_arm.launch.py` 末尾追加 `presets_file:=/ws/Odin-Nav-Stack2/robots/a2/arm_presets.yaml`。落盘文件是 PC3 现场资产，不进仓库、不被 `deploy_to_a2.sh` 覆盖或删除，删除该文件即恢复默认预设位。
   - **3B) 底盘遥控 / 建图模式 + Web 控制台**（未接 ODIN1 雷达可将 `--no-rgb` 改为 `--mock-odin`；同时联调 PiPER 机械臂时在 `--no-rgb` 后追加 `--with-arm`，不写方括号）：
     ```bash
     ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "
       cd /ws/Odin-Nav-Stack2 && \
       bash scripts/ons2_a2.sh --mapping --no-rgb && \
       tmux new-window -t ons2_a2 -n web \"source /opt/ros/jazzy/setup.bash && source /ws/Odin-Nav-Stack2/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=98 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset CYCLONEDDS_URI && export PYTHONPATH=/ws/Odin-Nav-Stack2/scripts/lib:/ws/Odin-Nav-Stack2/NeuPAN:/ws/Odin-Nav-Stack2:\\\${PYTHONPATH:-} && cd /ws/Odin-Nav-Stack2 && python3 -m web_console.run --port 18090 2>&1 | tee ~/a2_logs/web_console.log\"
     "'
     ```
     浏览器打开 `http://<DOG_IP>:18090` → 点击 **「开启人工接管」** → 调小线/角速度并用 `W/S/A/D/Q/E` 测试前后、横移与转向及 `0.4 s` 松手停稳；物理遥控器始终保留最高优先级。
   - **3C) 一键启动（日常推荐；在 PC3 宿主机执行，脚本自动进入容器；`--mapping` 遥控/建图模式 + 真实 ODIN1 + PiPER 机械臂桥 + Web 控制台 + Foxglove）**：
     ```bash
     ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh start --dry-run'   # 只打印将传给 ons2_a2.sh 的参数，不启动任何进程
     ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh start'             # 启动并等待 Web 控制台 :18090 就绪
     ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh status'            # 查看会话窗口、端口与日志
     ssh -t unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh attach'         # 进入 tmux 会话（Ctrl-b d 退出）
     ssh unitree@<DOG_IP> 'bash ~/Odin-Nav-Stack2/scripts/ons2_a2_web.sh stop'               # 安全停机（StopMove + 机械臂定姿冻结 + 清理）
     ```
     不传 `--no-rgb` / `--with-rgb` 时相机开关沿用 `control_command.yaml`，画面用上位机 **「开启相机」** 按钮；未接 ODIN1 加 `--mock-odin`，不接机械臂加 `--no-arm`，需要降负载加 `--no-rgb`，其余参数透传给 `scripts/ons2_a2.sh`。启动不会让底盘站立、也不会使能机械臂；上位机操作同 3A/3B，此方式下示教的预设位写入 PC3 的 `robots/a2/arm_presets.yaml`，重启后保留。

4. **远程 ODIN1 建图与数据回传（`scripts/a2_map.sh`）、地图分发、自主巡检与停机**：
   ```bash
   # 4A) 推荐（指南 §1B+§2）：远程一键开启 ODIN1 离线录制 (.olx) 与 Web(:18090)，走完按 [Enter] 自动 SIGINT 落盘、复位 recorddata=0 并回传至 ../a2_maps/<MAP_NAME>/
   ./scripts/a2_map.sh unitree@<DOG_IP> --name <MAP_NAME>
   # 若需分步防断网：./scripts/a2_map.sh start unitree@<DOG_IP> --name <MAP_NAME> -> ./scripts/a2_map.sh finish unitree@<DOG_IP>
   # 上传至 XAI (https://mindcloudx.ai/) 或 MindCloud Studio 导出 .pcd/.bin 后一键转栅格并推回 PC3：
   ./scripts/a2_map.sh convert --pcd <下载的.pcd> --bin <下载的.bin> --name <MAP_NAME> --target unitree@<DOG_IP> --push

   # 4B) 备选（指南 §6 ROS 2 机载直出）：直接生成 <MAP_NAME>.{bin,pcd,pgm,yaml} 并回传本机
   # ./scripts/a2_map.sh unitree@<DOG_IP> --mode online --name <MAP_NAME>

   # 4C) 已有本地三件套时直接下发至目标机器狗：
   ./scripts/deploy_to_a2.sh unitree@<DOG_IP> --skip-code --push-map <本地地图前缀> --map-name <MAP_NAME>

   # 启动自主巡检（关闭 RGB/DTOF 降载 + 开启 Web 控制台 http://<DOG_IP>:18090；接机械臂加 --with-arm）
   ssh unitree@<DOG_IP> 'docker exec -d ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2.sh --map=<MAP_NAME> --no-rgb --with-web"'

   # 安全停机（发送 SIGINT 触发底盘 StopMove 与机械臂定姿冻结，并清理节点）
   ssh unitree@<DOG_IP> 'docker exec ons2_a2_runtime bash -lc "cd /ws/Odin-Nav-Stack2 && bash scripts/ons2_a2_stop.sh"'
   ```

---

## 四、研发维护：门禁校验与双仓同步

- **本机门禁 Harness**（在 `Odin-Nav-Stack2/` 下执行）：
  `./scripts/verify_a2.sh`（覆盖仓库白名单、Gitee 防泄露、`init: true`、依赖钉死、现场排除保护、CLI 无副作用、`a2_map.sh --dry-run`/离线 `convert` 门禁、双模式编译单测、`web_console` 单测及 `bringup`/`a2_arm` Launch 契约校验）。
- **双仓同步推送**（在工作区根目录执行 `./sync_a2_remotes.sh`）：
  - `./sync_a2_remotes.sh --status`：只读核对 `local` / `github` / `gitee` 提交差异与 Gitee 端新增提交；
  - `./sync_a2_remotes.sh`：先推 GitHub 纯净主干，再在临时 detached worktree 中将新增提交合并到 `gitee/feat/unitree-a2` 并同步双边 `docs` 分支；
  - 若同事直接在 Gitee 修复了业务代码，只能通过 `git -C Odin-Nav-Stack2 cherry-pick <sha>` 回流，**严禁反向 `git merge gitee/feat/unitree-a2`**。
