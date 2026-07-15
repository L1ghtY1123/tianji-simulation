# cuRobo、Marvin Web 与数字孪生集成设计

日期：2026-07-15

## 目标与约束

在不改变 Marvin 控制器执行协议的前提下，为 `marvin_web.py` 的笛卡尔正式规划增加 `MOVLA` / `cuRobo` 选择器，并让仿真控制台直接运行最新 `tianji_base` 中的 Web。两种规划器都必须向既有预览、碰撞门禁和 `robot.run_pln_cart()` 提供相同语义的 `(pts, pset)`。

所有业务代码改动用以下整行注释包围：

```python
# ==================== SDK_CUROBO 修改开始：说明 ====================
...
# ==================== SDK_CUROBO 修改结束 ====================
```

已确认的源模型如下：

- Web：`/home/cgy/projects/tianji_base/grippers/marvin_with_grippers.urdf`
- MuJoCo 快照：`/home/cgy/projects/tianji-simulation/assets/marvin_urdf/marvin_with_grippers.urdf`
- 两者 SHA256 均为 `a260658c176c458f54ae4545d037442345e22da2f73fa772cc787110ef75afc7`，使用 JODELL RAG100 夹爪。
- 现有 `SDK_curobo/robot_config/marvin_gui_dual.yml` 声明的源哈希为 `3fca8f...`，使用 Robotiq 夹爪，必须重新生成。

## 方案比较

### 方案一：宿主机 cuRobo 规划服务（采用）

`tianji-simulation` 在 cuRobo-MuJoCo 环境中运行常驻规划服务。Docker 内的 Web 选择 cuRobo 时调用该服务，收到关节轨迹后在 Web 进程内创建原生 `CPointSet`。

优点：无需把 CUDA/cuRobo 安装进 `python:3.12-slim` 控制台容器；规划器与 MuJoCo 场景同源；不改变虚拟控制器协议。代价是增加一个仅宿主机与内部 Docker 网络可访问的服务接口。

### 方案二：在 Web 容器内直接运行 cuRobo（不采用）

需要重做 CUDA 镜像、GPU 透传和 Python/cuRobo 版本组合，扩大控制台容器职责，启动和部署成本高。

### 方案三：在虚拟控制器内拦截轨迹并重规划（不采用）

虚拟控制器只收到关节轨迹，没有原始笛卡尔目标、速度约束和规划器选择信息。扩展 UDP 协议会偏离真实控制器行为，且不能用于未来真机部署。

## 系统职责

### `tianji_base/SDK_curobo`

- 使用最新 RAG100 组合 URDF 生成一份双臂碰撞球 YAML，并在其中记录完整源路径、SHA256 和生成参数。
- 从同一份双臂 YAML 在内存中派生 A/B 两个七轴单臂规划配置，不拆成两个 YAML。
- 提供纯规划接口：输入 A/B、起始关节角、目标 TCP 位姿、`vel`、`acc`、`freq_hz` 和场景；输出 `N x 7`、单位为度的 Python 关节轨迹。
- 保留 `MarvinPointSetAdapter`，由 Web 进程把返回轨迹封装成原生 `CPointSet`。

### `tianji-simulation`

- `scripts/run_digital_twin.py` 为 MuJoCo 后端启动/停止独立 cuRobo 服务进程；服务崩溃不能拖垮虚拟控制器。
- 规划服务通过可配置的 `TIANJI_BASE_ROOT`（默认 `/home/cgy/projects/tianji_base`）导入唯一一份 `SDK_curobo`，不在 `tianji-simulation` 中复制第二份规划器源码。
- `marvin/scenes.py` 继续作为 `none` / `pickplace` 的场景真源，并提供中立的桌面、桌腿和方块描述；第一阶段 cuRobo 只转换固定桌面与桌腿，MuJoCo 仍创建全部动态方块。
- `scripts/sim_console_docker.sh` 挂载 `/home/cgy/projects/tianji_base`，以该目录为工作目录启动 `marvin_web.py`，并注入规划服务地址。
- `marvin/twin/protocol.py`、`controller.py`、`mailbox.py` 和 `mujoco_bridge.py` 不承担运动规划，继续执行已经生成的 50 Hz 关节轨迹。

### `marvin_web.py`

- 笛卡尔规划区增加一个全局规划器选择器：`MOVLA` / `cuRobo`。
- 选择器默认值为 `MOVLA`，保持现有行为；页面明确显示当前选项，每次正式规划都把选项随请求发送到后端。
- 选择器只影响 `/api/planning/cart`，即笛卡尔“①计划”和“规划到 Tracker”。
- Tracker 拖动的约 16 Hz 实时 IK 预览、XYZ 点动、关节规划继续使用现有路径，不调用完整 cuRobo 规划。
- `MOVLA` 分支保留现有源码和行为；`cuRobo` 分支调用规划服务，得到 `pts` 后用同一 `Marvin_Kine` 实例创建 `pset`。
- 规划结果记录实际使用的规划器；执行时只执行已保存轨迹，不受之后切换选择器影响。
- 规划取消、覆盖、执行完成和直接执行的所有路径都释放对应 `pset`；Tracker 实时预览只读取末点，随后立即释放其临时 `pset`，避免两种规划器共同放大现有内存泄漏。

## 数据流和接口

Web 到规划服务的请求：

```json
{
  "arm": "A",
  "start_joints_deg": [0, 0, 0, 0, 0, 0, 0],
  "start_xyzabc_mm_deg": [0, 0, 0, 0, 0, 0],
  "goal_xyzabc_mm_deg": [0, 0, 0, 0, 0, 0],
  "world_from_arm_base": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
  "vel_mm_s": 300,
  "acc_mm_s2": 300,
  "freq_hz": 50
}
```

场景由启动规划服务的 `run_digital_twin.py --scene ...` 决定，Web 请求不能覆盖它；服务的健康检查返回当前场景，避免 Web 与仿真对同一规划使用不同世界。

服务成功响应：

```json
{
  "ok": true,
  "planner": "curobo",
  "points_deg": [[0, 0, 0, 0, 0, 0, 0]],
  "dt_s": 0.02
}
```

只有 `points_deg` 跨进程传输。`ctypes.c_void_p`/`CPointSet` 是进程本地资源，不能通过 HTTP 传递。Web 在收到点以后调用既有 SDK 创建、写入和回读 `pset`，最终仍执行：

```python
robot.run_pln_cart(arm, pset)
```

## 坐标、时间与碰撞

- Web 已把指尖目标换算成机械臂基坐标系下的 TCP/法兰目标；cuRobo 不得重复应用 EE 偏移。
- A/B 分别使用 Web 已有的 `T_world_base`，将毫米平移换成米，将 ABC 角转换为 cuRobo 四元数。
- 输入输出关节顺序固定为 `Joint1..Joint7_L/R`；Web/SDK 使用度，cuRobo 内部使用弧度。
- 输出固定按 `freq_hz` 重采样；当前虚拟控制器 `TRAJ_DT=0.02`，正式执行要求 `freq_hz=50`。
- 输出至少六点，首点与 `ref_joints` 一致，末点 FK 满足目标 TCP 位姿，全轨迹满足关节限制和自碰撞约束。
- `pickplace` 的桌面和桌腿始终作为 cuRobo 障碍物。第一阶段不把动态方块加入 cuRobo 世界：现有 Web 请求没有目标物 ID，规划服务也没有可靠的实时方块位姿；把初始方块位置长期当成障碍物会在抓取或搬运后形成错误场景。动态目标物、非目标方块和抓取后的 attached object 留到后续增加明确状态接口后接入，不能用“距离目标最近”这类启发式规则代替。
- 单臂 cuRobo 接口没有另一臂实时关节状态，双臂互碰仍由 Web 现有全轨迹碰撞门禁复查。

## 错误处理与安全

- 用户选择 cuRobo 后，服务不可用、超时、模型哈希不一致、起点无效、IK失败或轨迹优化失败都直接返回 cuRobo 失败；不静默回退 MOVLA。
- 失败时不创建/不保留可执行 `pset`，也不上传任何轨迹。
- Web 展示简短错误，规划服务记录阶段化详细错误与 A/B、起点、目标、场景信息。
- Docker 内部网络隔离保持不变，仿真控制台不能访问真实机器人地址。
- 启动时校验 YAML 中的 URDF SHA256；不一致则拒绝启动 cuRobo 服务。

## 代码改动范围

`tianji_base`：

- `SDK_curobo/build_dual_robot_model.py`
- `SDK_curobo/robot_config/marvin_gui_dual.yml`
- `SDK_curobo/curobo_marvin_planner.py`
- `SDK_curobo` 相关测试
- `marvin_web.py`
- `web/templates/index.html`
- `web/static/app.js`
- 必要的 Web 集成测试

`tianji-simulation`：

- `scripts/sim_console_docker.sh`
- `scripts/run_digital_twin.py`
- `marvin/scenes.py`
- 新增 cuRobo 服务与场景适配模块
- 新增服务及端到端测试

## 验证

1. 比较 Web URDF、仿真 URDF 和 YAML 源哈希，确认均为 RAG100 模型。
2. 验证生成的单一双臂 YAML 包含 A/B 七轴、RAG100 碰撞链接和有效自碰撞矩阵。
3. 对 A/B 已知有效起点运行 cuRobo IK与轨迹规划测试。
4. 验证 MOVLA 和 cuRobo 两个分支均返回兼容 `(pts, pset)`，且 cuRobo 分支不会调用 `FX_Robot_PLN_MOVLA_C`。
5. 验证选择器只影响正式笛卡尔规划，不影响 Tracker 实时预览和 XYZ 点动。
6. 验证 cuRobo 失败不回退 MOVLA、不生成可执行计划。
7. 启动 MuJoCo、规划服务和 Docker 控制台，分别用 A/B 在 `pickplace` 场景完成规划、预览和执行。
8. 搜索所有新增/修改业务块，确认均有整行 `==================== SDK_CUROBO` 标记。
