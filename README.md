# Tianji Simulation（Isaac / MuJoCo 数字孪生）

天机 Marvin M6 双臂机器人的数字孪生:以真机控制器的 UDP 协议(cmd :4729 /
state :4730)对外提供 Isaac Sim 6.0.1 与 MuJoCo 两种后端,配套多人隔离的
Docker 仿真控制台与 LeRobot 数据采集。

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
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji-simulation"
source scripts/sim_user_profile.sh          # 每个终端都要
scripts/run_mujoco_docker.sh --gui --detach # MuJoCo 后端
scripts/sim_console_docker.sh --backend mujoco --with-curobo
"$TIANJI_BASE_ROOT/scripts/open_web_gpu.sh" "http://$TIANJI_SIM_CONSOLE_IP:8000"
```

`sim_user_profile.sh` 默认把相邻的 `tianji_base` 设置为
`TIANJI_BASE_ROOT`。MuJoCo 从其中的
`extensions/models/pickplace-scene/scene_runtime` 读取唯一场景定义；需要选择其他
checkout 时只能整体设置 `TIANJI_BASE_ROOT`，不支持单独替换场景 Extension，以免
MuJoCo 与 Web 加载不同版本。构建 MuJoCo 镜像时，启动脚本通过 Docker named build
context 把该 CPU-only 场景包烘焙进镜像；live source 模式会用只读挂载覆盖。

Isaac 后端、真机、数据采集与发布流程见 Wiki。

MuJoCo 机器人默认读取所选 `TIANJI_BASE_ROOT` 下的
`extensions/models/marvin-model/resources/Marvin_M6_RAG100P_description/Marvin_M6_RAG100P_relpath.urdf`，
与 Web 使用同一带头部、双腕相机网格的模型。保留 URDF 的视觉网格与 mimic
关系，相机外观不额外生成球形代理或碰撞体。Docker live 模式只读挂载该公开资源目录；
夹爪开合比例按 URDF 驱动关节上下限映射，完全闭合为 0.8 rad，与 Web 模型一致。
构建镜像时从同一 base checkout 烘焙模型。启动后修改模型需重启 twin。
独立运行且 base 模型不存在时使用 `assets/marvin_urdf/marvin_with_grippers.urdf`；
运行 `python scripts/sync_urdf_snapshot.py` 更新该便携快照。`--urdf` 可显式选择模型。
Isaac 入口仍使用独立的旧 Robotiq USD，尚未迁移到此 RAG100P URDF。

MuJoCo 导入时会把 OBJ 的多个分组临时合并，避免只显示首组而漏掉夹爪外壳、
连杆和紧固件；碰撞网格使用独立资产名，避免同名 OBJ/STL 被导入器混用。
这些临时文件随 runtime 保留，支持场景重新编译，原始 URDF/网格不改写。
双臂关节配色及腕相机蓝色与 Web 一致，夹爪接触仍使用 URDF 指定的碰撞体。
离线回归：`python -m pytest test/test_mujoco_robot_visuals.py test/test_camera_robot_model.py -q`。

虚拟控制器轨迹参考与离线回归见 [轨迹跟随说明](docs/TRAJECTORY_REFERENCE.md)。

`run_mujoco_docker.sh --stop` 先正常停止当前用户拥有的容器。若 Docker 正在执行
`--rm` 自动删除，脚本最多等待 10 秒确认容器消失；清理仍失败时返回错误并保留
Docker 原始原因，不强制删除仍在运行的容器。

后台（`--detach`）运行时，MuJoCo 退出后保留停止容器，供 `docker inspect` 查看退出码、
OOM 状态，以及 `docker logs` 读取日志（10 MB × 2 轮转）。正常 `--stop` 或再次启动
仍清理本用户的旧容器；排查意外退出应先读日志，再停止或重新启动。无需重建镜像。
