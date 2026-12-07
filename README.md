# Tianji Simulation

在 Ubuntu 工作站进入 Simulation 仓库，每次选择一条启动命令。

```bash
cd /home/guangyu/projects/tianji-simulation
bash start.sh --mujoco   # MuJoCo，在 ThinLinc 显示窗口，也是默认模式
bash start.sh --isaac    # Isaac Sim 6.0.1，无窗口，有三路 RGBD
```

`bash stop.sh` 停止当前后端。两个后端共用一个 Compose 服务和控制器 IP。MuJoCo 和 Isaac 分别保存各自的手动布局。切换会重建仿真进程，双臂初始化到 `resources/observe_pose.json`。在任务结束后切换，再通过 Base 准备设备。

Agent 通过 WebSocket 连接 Base。Base 在专用 Docker 内网上向 Simulation 发送控制指令、管理场景并读取相机。控制器使用 UDP 4729/4730，RGBD 与场景服务分别使用 TCP 8766 和 8767。Agent 仓库的 `bash start.sh simulation` 选择仿真 Base，`real` 选择真机 Base。

Isaac 默认每 20 ms 推进一次 PhysX，与控制盒 50 Hz 的轨迹点周期一致。控制盒使用独立的 SDK 状态反馈线程。M6 关节机构的 PhysX 位置求解最多使用 128 次迭代，速度迭代、夹爪驱动和碰撞几何沿用模型。相机只在初始化、场景变更、观测、预览或录像时取样。物理进程冻结实测双臂和场景刚体位姿，独立的 RTX 进程按同一曝光时刻渲染三相机和录像用的外部视角。录像逐帧取 RGB，按需观测取同步 RGBD。四个 RAG 指垫沿用工作台原有的接触几何和抗扭接触半径。仿真装配时将指垫静摩擦系数设为 1.5、动摩擦系数设为 1.2，PhysX 按接触双方的较大系数组合摩擦力。工件受重力，夹持和释放由物理接触产生。

两个引擎模拟机器人本体和控制盒。控制盒按 `TIANJI_SIM_CONSOLE_IP` 接收 Base 的 UDP、夹爪通道及相机、场景请求。Compose 默认取本实例网段的 `.2`，独立运行默认取 `127.0.0.1`。容器自身可读取本地健康检查。

Base 使用 Marvin SDK 下发单臂或双臂位置轨迹，双臂默认依次提交 A、B 两个点集。普通关节阻抗使用 SDK 设置的七轴刚度和阻尼。虚拟控制器会拒绝当前未实现的拖动、笛卡尔阻抗、力控、PVT 和释放模式。EtherCAT 总线、驱动器故障及真机力传感器响应需要在硬件上验证。

MuJoCo 使用 EGL 渲染相机并在 ThinLinc 显示总览。Isaac 在无窗口模式下组合 RoboLab 的 `assets/robots/tianji_m6_rc1.usda` 和 `assets/scenes/_tianji_pickplace_m6.usda`。后者引用 G44，包含 AtlasBackground 三维高斯房间、地面、灯光、台柜和道具。RTX 用场景材质、纹理和 G44 的 `resources/ATLAS_RENDER.json` 渲染 RGB。深度来自同一物理步的光轴深度，单位为毫米。三路相机的内外参来自该发布包的 `resources/CAMERAS.json`，安装节点由 `resources/CAMERA_PRIMS.json` 指定。M6 和夹爪使用该包的 URDF 关节链与 USD PhysX articulation。

Isaac 首次启动读取 RoboLab 原布局，在状态卷的 `isaac/` 子目录保存以后的手动修改。MuJoCo 继续读取状态卷根目录的布局。Agent 控制台「仿真场景」通过 Base 编辑当前后端。Isaac 原布局可编辑主桌桌板、左右蓝盒和黑色工件。两个小台柜（含各自台面）固定在原场景位置。主桌桌腿属于房间扫描。RoboLab 把左右内衬分别挂在对应蓝盒下面，移动或旋转盒体时，内衬外观和碰撞体一起跟随。操作员可另加几何体或 CAD，勾选「录制四视角视频」后可在「实验回放 → 视频」查看三台机器人相机和外部相机的同步画面。外部相机位于主桌前沿木架上，朝向机器人正面，可同时看到双臂和左右盒。

Isaac 只读挂载工作站上的运行环境和模型。其他部署可以通过以下变量指定路径。

| 环境变量 | guangyu 工作站路径 |
| --- | --- |
| `TIANJI_ISAAC_ENV` | `/mnt/ssd/RoboLab/.venv`，包含 Isaac Sim 6.0.1、Python 3.12、Warp、SciPy 和 trimesh |
| `TIANJI_ROBOLAB_ASSETS` | `/mnt/ssd/RoboLab/assets` |
| `TIANJI_M6_RELEASE` | `/mnt/tnas/environment/TIANJI_PICKPLACE_ATLASBLUE_M6_UPSTREAM_SELF_OFF_RC1` |

机器人与场景入口按 RoboLab 版本 `08ac4f5fffa800b3a339737936f7d3f6193e0b14` 核对。首次缺少容器镜像时，启动脚本使用 `docker/isaac/Dockerfile` 构建系统运行环境。

## 📖 文档统一在实验室 Wiki

**所有使用文档、工作流、排错指南都在 Wiki(本 README 不再维护长文档):**

- **在线 Wiki:<http://192.168.3.38:8090>**(上机准备 / MuJoCo / Isaac /
  真机 / 开发循环 / 数据平台 / 故障排查)
- Wiki 源码仓库:`embodied_ai_institue/handbook`(改文档走正常 Git 流程)
- 离线单文件版:[docs/SHARED_WORKSTATION_ZH.html](docs/SHARED_WORKSTATION_ZH.html)
  (无网络时用,内容以 Wiki 为准)
- 多人规范细则:[docs/MULTI_USER.md](docs/MULTI_USER.md)

## 独立资源与运行

在本项目执行 bash start.sh / bash stop.sh，仅管理 Simulation。Base、Agent 和算法在各自项目分别启动。旧控制台脚本已移交 Base，Simulation 不启动 Web 或算法。

MuJoCo 默认读取本项目 assets/marvin_urdf/marvin_with_grippers.urdf 及 resources/rgbd/calibration.json。模型与相机网格已烘焙进镜像，不挂载、不导入 Base 的代码或模型目录。通过 --urdf、TIANJI_SIM_ROBOT_URDF、TIANJI_SIM_CALIBRATION 显式覆盖数据路径。模型升级须执行 python scripts/sync_urdf_snapshot.py --source <URDF 文件>，更新自有副本及来源记录后重建；不会自动跟随另一个仓库的变化。

场景服务通过 Base 接收、校验并保存网格和配置。物理场景使用 `marvin/scene_config.py` 中的协议。

独立构建：docker build -f docker/mujoco/Dockerfile -t tianji-simulation:0.1.0-guangyu . 。不使用额外构建上下文。启动脚本可独立创建协议网络，状态卷沿用历史名称以保留已有场景，不要求 Base 或 Luna 先运行。

MuJoCo 导入时会把 OBJ 的多个分组临时合并，避免只显示首组而漏掉夹爪外壳、
连杆和紧固件；碰撞网格使用独立资产名，避免同名 OBJ/STL 被导入器混用。
这些临时文件随 runtime 保留，支持场景重新编译，原始 URDF/网格不改写。
仿真机器人与立柱为灰白色，夹爪和相机为黑色；Base 常规 Web 孪生保留原始彩色。显示材质不改几何，夹爪接触仍使用 URDF 指定的碰撞体。
离线回归：`python -m pytest test/test_mujoco_robot_visuals.py test/test_camera_robot_model.py -q`。

虚拟控制器轨迹参考与离线回归见 [轨迹跟随说明](docs/TRAJECTORY_REFERENCE.md)。

`run_mujoco_docker.sh --stop` 先正常停止当前用户拥有的容器。若 Docker 正在执行
`--rm` 自动删除，脚本最多等待 10 秒确认容器消失；清理仍失败时返回错误并保留
Docker 原始原因，不强制删除仍在运行的容器。

后台（`--detach`）运行时，MuJoCo 退出后保留停止容器，供 `docker inspect` 查看退出码、
OOM 状态，以及 `docker logs` 读取日志（10 MB × 2 轮转）。正常 `--stop` 或再次启动
仍清理本用户的旧容器；排查意外退出应先读日志，再停止或重新启动。无需重建镜像。

在 Agent 配置页选择 CAD 和摆放位置后，Base 将通用三角网格、凸碰撞件和带版本号的物体列表转发到 Simulation 的私有场景服务。
支持 box/sphere/cylinder/capsule/ellipsoid/mesh、颜色、质量、固定状态和逐物体重力。
自由物体关闭重力后仍可被推动；固定物体不参与自由运动。两个夹爪的显示和碰撞网格均不含导线。

隔离部署在本项目单独启动并等待物理/相机就绪后，由用户在 Base 仓库执行
`bash start.sh`，
最后在 Agent 仓库运行原入口 `bash start.sh`。物理配置保存在 Compose
的 `simulation-state` 卷中，只持久化编译成功的版本。场景变化保留机器人关节状态；
新物理版本尚未渲染时，RGBD 接口拒绝旧帧。Base 的孪生场景编辑不会改变此处的物理场景。
场景写入与应用都由 Simulation 检查控制器状态：双臂禁用、无轨迹上传/执行、夹爪静止时才允许；
场景修改期间，虚拟控制器串行处理场景切换和新的控制命令。
