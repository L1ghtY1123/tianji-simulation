# Tianji Simulation（Isaac / MuJoCo 数字孪生）

天机 Marvin M6 双臂机器人的数字孪生:以真机控制器的 UDP 协议(cmd :4729 /
state :4730)对外提供 Isaac Sim 6.0.1 与 MuJoCo 两种后端,配套多人隔离的
Docker 仿真控制台与 LeRobot 数据采集。

在本仓库执行 `bash start.sh` 启动 Simulation，在同一目录执行 `bash stop.sh` 停止。容器名为 `tianji-simulation-<实例>`。实例名默认取当前 Unix 用户，可通过 `TIANJI_SIM_INSTANCE` 指定；与 Base 使用相同的实例、`TIANJI_SIM_DOCKER_NETWORK` 和 `TIANJI_SIM_PREFIX`。沿用既有部署时可用 `TIANJI_MUJOCO_IMAGE` 和 `TIANJI_SIM_STATE_VOLUME` 选择已有镜像和场景卷。
桌面窗口沿用当前 Ubuntu 会话的 `DISPLAY` 和 X11 授权。
三相机 RGBD 继续使用 EGL 渲染，桌面窗口与机器人控制来自同一个仿真实例。

在 Agent 控制台勾选「录制四视角视频」时，Base 请求相机服务的 `GET /v1/recording-views`。MuJoCo 从同一物理帧渲染固定外部视角及头部、左腕、右腕三个相机视角，返回带共同序号和采集时间的四张 JPEG。外部相机按需渲染。Agent 编码并保存四路同步 MP4。
ThinLinc 桌面窗口使用 Mesa 软件渲染；当前 Simulation 限额为 3 逻辑核，
显示渲染线程 `LP_NUM_THREADS=1`。空闲观测实测约实时运行、三相机约 10 FPS；
该检查不代表抓放任务已完成验收。桌面授权由启动脚本从本会话复制到用户私有缓存，
只读挂载给仿真容器，不修改桌面的访问控制。窗口默认显示完整工作台，Tab 可切换面板。
镜像、IP、挂载和网络参数保存在 `deploy/simulation.compose.yaml`，日常不用输入。
随后用户分别在 Base 和 Luna 仓库手动启动各自服务；没有联合启动入口。
原 `scripts/start_luna_base.sh` 会同时启动 Simulation 与 Base，现已拆成这两个项目各自的命令。
MuJoCo 每次启动在第一帧反馈前按 `resources/observe_pose.json` 初始化双臂并保持，
与 Base 的内置 `observe` 和 Luna 的观测目标一致。模型零位不变，场景重新编译保留当前关节。
配置来源为随项目保存的真机 observe A/B 关节值；启动初始化不依赖 Base 连接。

## 📖 文档统一在实验室 Wiki

**所有使用文档、工作流、排错指南都在 Wiki(本 README 不再维护长文档):**

- **在线 Wiki:<http://192.168.3.38:8090>**(上机准备 / MuJoCo / Isaac /
  真机 / 开发循环 / 数据平台 / 故障排查)
- Wiki 源码仓库:`embodied_ai_institue/handbook`(改文档走正常 Git 流程)
- 离线单文件版:[docs/SHARED_WORKSTATION_ZH.html](docs/SHARED_WORKSTATION_ZH.html)
  (无网络时用,内容以 Wiki 为准)
- 多人规范细则:[docs/MULTI_USER.md](docs/MULTI_USER.md)

## 30 秒上手(已完成上机准备的用户)

```bash
bash start.sh
```

在 Base 项目的独立终端运行 `bash start.sh`；在 Agent 项目选择对应的 Base 地址。

MuJoCo 从本仓库载入机器人模型和相机标定，启动时生成机器人和地面。Agent 的手工场景面板通过 Base 提交配置，Simulation 校验、编译并保存物理场景。

Isaac 后端、真机、数据采集与发布流程见 Wiki。

MuJoCo 和 Docker 镜像均使用 `assets/marvin_urdf/marvin_with_grippers.urdf` 及其引用的网格。Base 和 Simulation 各自保存一份相同的机器人 URDF 和网格。更新机器人模型时，在 Simulation 仓库运行 `python scripts/sync_urdf_snapshot.py --check --source <Base的URDF路径>` 检查一致性。去掉 `--check` 可从所选 URDF 更新仿真副本。运行时可用 `--urdf` 显式选择模型。
三台虚拟相机由 `resources/rgbd/calibration.json` 的内参和安装变换生成。仿真相机通过 `GET /v1/calibration` 发布同一份标定，每组 RGBD 携带其版本。修改仿真标定后重启 Simulation。真机相机的标定由 Base 管理。
Isaac 入口仍使用独立的旧 Robotiq USD，尚未迁移到此 RAG100P URDF。

MuJoCo 导入时会把 OBJ 的多个分组临时合并，避免只显示首组而漏掉夹爪外壳、
连杆和紧固件；碰撞网格使用独立资产名，避免同名 OBJ/STL 被导入器混用。
这些临时文件随 runtime 保留，支持场景重新编译，原始 URDF/网格不改写。
仿真机器人与立柱为灰白色，夹爪和相机为黑色；Base 常规 Web 孪生保留原始彩色。显示材质不改几何，夹爪接触仍使用 URDF 指定的碰撞体。
离线回归：`python -m pytest test/test_mujoco_robot_visuals.py test/test_camera_robot_model.py -q`。

虚拟控制器按所连接 SDK 的命令帧报告对应的版本号（`FX` 为 `100343`，`FY` 为 `100343007`）。旧版 FY 客户端可在仿真启动参数中指定 `--controller-version 100343`。

虚拟控制器轨迹参考与离线回归见 [轨迹跟随说明](docs/TRAJECTORY_REFERENCE.md)。

`run_mujoco_docker.sh --stop` 先正常停止当前用户拥有的容器。若 Docker 正在执行
`--rm` 自动删除，脚本最多等待 10 秒确认容器消失；清理仍失败时返回错误并保留
Docker 原始原因，不强制删除仍在运行的容器。

后台（`--detach`）运行时，MuJoCo 退出后保留停止容器，供 `docker inspect` 查看退出码、
OOM 状态，以及 `docker logs` 读取日志（10 MB × 2 轮转）。正常 `--stop` 或再次启动
仍清理本用户的旧容器；排查意外退出应先读日志，再停止或重新启动。无需重建镜像。

手工场景与 CAD 选择完全在 Luna 配置页完成。Simulation 的私有管理端口 8767 接收
Base 转发的通用三角网格、凸分解件和带版本号的物体列表。
支持 box/sphere/cylinder/capsule/ellipsoid/mesh、颜色、质量、固定状态和逐物体重力。
自由物体关闭重力后仍可被推动；固定物体不参与自由运动。两个夹爪的显示和碰撞网格均不含导线。

隔离部署在本项目单独启动并等待物理/相机就绪后，由用户在 Base 仓库执行
`bash start.sh`，
最后在 Agent 仓库运行原入口 `bash start.sh`。物理配置保存在 Compose
的 `simulation-state` 卷中，只持久化编译成功的版本。场景变化保留机器人关节状态；
新物理版本尚未渲染时，RGBD 接口拒绝旧帧。物理场景仅由 Simulation 保存。
场景写入与应用都由 Simulation 检查控制器状态：双臂禁用、无轨迹上传/执行、夹爪静止时才允许；
编译期间互斥控制命令。这些条件由 Simulation 在应用变更时再次核验。
