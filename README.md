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
scripts/sim_console_docker.sh --backend mujoco
"$TIANJI_BASE_ROOT/scripts/open_web_gpu.sh" "http://$TIANJI_SIM_CONSOLE_IP:8000"
```

Isaac 后端、真机、数据采集与发布流程见 Wiki。
