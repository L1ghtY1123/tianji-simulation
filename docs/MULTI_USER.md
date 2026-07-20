# 共享工作站多人操作手册：真机与隔离仿真

本文是 Tianji 共享工作站的多人使用规范，目标是同时满足以下场景：

- 一名明确指定的操作员通过 Web 控制真实 Marvin 机器人；
- 其他用户分别使用自己的 MuJoCo 或 Isaac 数字孪生开发 Web；
- 各仿真实例的固定 UDP 端口、Web、容器、网络和相机端口互不冲突；
- 不让仿真容器意外访问真机局域网。

另有两份配套文档：

- [真机 Web 中文操作指南](../../tianji_base/docs/REAL_ROBOT_WEB_ZH.md)
- [真机与仿真 HTML 图文版指南](SHARED_WORKSTATION_ZH.html)

## 一、必须遵守的规则

1. 同一台真实 Marvin 只能有一个受管理的 `--mode real` 控制端（日常开发实例名
   为 `<用户名>-dev`，由 `real_web_dev.sh` 创建；正式发布用 `real-main`）。
   无论实例名是什么，固定的 `tianji-base-real-singleton-lock` 都会阻止第二个。
2. 旁观者使用只读 Viewer，不得再启动一个机器人 SDK/Web 控制端。
3. 每名仿真用户必须使用自己的 Unix 账号、代码目录、Docker 网络、容器名和固定 IP。
4. 每个终端在运行仿真命令前都必须重新加载自己的 profile。
5. Docker 用户组等价于主机 root 权限。本方案主要防止误操作和端口冲突，不是对恶意用户的安全隔离。

## 二、整体拓扑

```text
真实 Marvin：192.168.1.190
        ^
        | 只允许一个控制端
        |
唯一真机控制端（host 网络，控制页面 127.0.0.1:8000；
  日常开发实例 <用户名>-dev，正式发布实例 real-main）
        |
        +---- real-team Viewer（仅 GET/HEAD，127.0.0.1:18080）

marvin-sim-<用户名>（Docker --internal，不能路由到真机 LAN）
        .1  主机网桥 / 该用户的主机 Isaac 控制器
        .2  该用户的 marvin_web 仿真控制台
        .3  该用户的 MuJoCo twin
```

一个用户分配默认只运行一个仿真后端。Isaac 和 MuJoCo 之间切换时，先停止该用户的 Web 控制台。确实需要同一用户同时运行两个后端时，应由管理员再分配一套网络和容器名。

## 三、新用户第一次准备工作

### 3.1 创建个人工作区并拉取两个仓库

每个用户都要有自己的可写工作区，两个仓库必须保持为相邻目录：

```text
/srv/robotics/shared/tianji/Workspace/<用户名>_workspace/
  tianji-simulation/
  tianji_base/
```

以当前登录用户为例：

```bash
WORKSPACE="/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace"
mkdir -p "$WORKSPACE"
cd "$WORKSPACE"

git clone \
  http://192.168.3.38:3000/embodied_ai_institue/tianji-simulation.git \
  tianji-simulation

git clone --recurse-submodules \
  http://192.168.3.38:3000/embodied_ai_institue/tianji_base.git \
  tianji_base
# --recurse-submodules 取回 Xinming/ 子模块（相机 SDK+运行时）；
# 已有 checkout 执行：git submodule update --init Xinming

test -x tianji-simulation/scripts/sim_user_profile.sh && \
  tianji_base/scripts/base_console_docker.sh --help | grep -q -- '--no-teleop' && \
  echo '发布检查 OK' || echo 'FAIL：该 revision 不含多人功能'
```

如果 `mkdir` 提示权限不足，请管理员创建目录并把 owner 设为对应用户；不要使用 `sudo git clone`，否则工作区会变成 root 所有。

最后一条发布检查必须打印 `发布检查 OK`；打印 `FAIL` 说明 clone 到的 revision 还没有包含多人隔离功能，应停止并联系管理员，不能照抄环境变量继续启动。

如果目录已经存在，不要再次 clone；分别进入两个仓库执行 `git status`，确认自己的修改后再 `git pull --ff-only`。

严禁多人共用同一份可写 checkout。仿真 Web 会以读写方式挂载相邻的 `tianji_base`，共享目录会让 Web 源码、设置和 `data/collected` 互相覆盖。Docker 依赖镜像可以共享，但源码、配置和采集数据不能共享。

### 3.2 Docker 权限

profile 固定使用系统 Docker：`unix:///var/run/docker.sock`，其 Docker Root 应为 `/var/lib/docker`。

当前 `jason`、`xuan`、`guangyu`、`haonan` 已有 Docker 权限，`ubuntu` 暂无。需要新增权限时，只能由管理员明确执行，例如：

```bash
USER_NAME='newuser'  # 替换为实际 Unix 用户名
sudo usermod -aG docker "$USER_NAME"
```

用户随后必须完全退出并重新登录。不要用 `sudo` 运行本文的 launcher，否则创建出的资源会归 root，正常用户无法安全管理。加入 Docker 用户组意味着获得近似 root 的权限，管理员必须评估后再授权。

## 四、固定分配表

以下地址在编写本文时已与本机路由和监听端口核对。VPN、Docker address pool 或现场网络变化后，管理员应重新检查。旧的 `172.30.0.0/24` 正在使用，不再分配给新实例。

| Unix 用户 | 当前 Docker 权限 | 网络/子网 | Isaac/主机 `.1` | Web `.2` | MuJoCo `.3` | 主机 Isaac 相机 |
|---|---:|---|---|---|---|---|
| `ubuntu` | 无 | `marvin-sim-ubuntu` / `172.31.10.0/24` | `172.31.10.1` | `http://172.31.10.2:8000` | `172.31.10.3` | `127.0.0.1:18710` |
| `jason` | 有 | `marvin-sim-jason` / `172.31.11.0/24` | `172.31.11.1` | `http://172.31.11.2:8000` | `172.31.11.3` | `127.0.0.1:18711` |
| `xuan` | 有 | `marvin-sim-xuan` / `172.31.12.0/24` | `172.31.12.1` | `http://172.31.12.2:8000` | `172.31.12.3` | `127.0.0.1:18712` |
| `guangyu` | 有 | `marvin-sim-guangyu` / `172.31.13.0/24` | `172.31.13.1` | `http://172.31.13.2:8000` | `172.31.13.3` | `127.0.0.1:18713` |
| `haonan` | 有 | `marvin-sim-haonan` / `172.31.14.0/24` | `172.31.14.1` | `http://172.31.14.2:8000` | `172.31.14.3` | `127.0.0.1:18714` |

每个网络统一使用：

- `.1`：主机网桥和该用户的 Isaac controller；
- `.2`：该用户的 Web 容器；
- `.3`：该用户的 MuJoCo twin；
- `.1:8765`：只在该用户内部网桥上暴露的相机代理；
- `127.0.0.1:187xx`：该用户在主机上的 Isaac 相机源。

不在表中的 Unix 用户必须先让管理员新增 slot，再修改 `scripts/sim_user_profile.sh`；不得复制其他用户的变量。

## 五、每个仿真终端都要加载 profile

在启动、查看状态或停止仿真资源的每一个终端中执行：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji-simulation"
source scripts/sim_user_profile.sh
```

profile 会根据 `id -un` 自动设置：

- 系统 Docker socket，并清除残留 Docker TLS 变量；
- 相邻的个人 `tianji_base` 路径；
- 网络、子网、网桥、Web 和 MuJoCo IP；
- 用户专属容器名、instance 名和 Isaac 相机端口。

检查输出：

```bash
docker info --format 'root={{.DockerRootDir}}'
printf 'user=%s network=%s web=%s camera=%s\n' \
  "$TIANJI_SIM_INSTANCE" \
  "$TIANJI_SIM_DOCKER_NETWORK" \
  "$TIANJI_SIM_CONSOLE_IP" \
  "$TIANJI_ISAAC_CAMERA_PORT"
```

Docker Root 应显示 `/var/lib/docker`。如果 launcher 又使用 `marvin-sim-net` 或 `172.30.0.2`，说明当前终端没有 source profile。

## 六、第一次创建个人仿真网络

MuJoCo 或 Web launcher 可以自动创建网络。主机 Isaac 必须在启动前看到 `.1` 网桥地址，因此每名用户第一次使用 Isaac 前执行一次：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji-simulation"
source scripts/sim_user_profile.sh

if ! docker network inspect "$TIANJI_SIM_DOCKER_NETWORK" >/dev/null 2>&1; then
  docker network create --driver bridge --internal \
    --subnet "$TIANJI_SIM_SUBNET" \
    --gateway "$TIANJI_SIM_BRIDGE_IP" \
    "$TIANJI_SIM_DOCKER_NETWORK"
fi
```

launcher 会检查现有网络是否为 `bridge`、是否设置 `--internal`，以及 subnet/gateway 是否与分配表一致。正常停止后故意保留该网络，后续 Isaac 才能继续绑定 `.1`；不要日常删除它。

## 七、使用 MuJoCo 开发 Web

MuJoCo 是多人并发开发的首选：twin、Web SDK 客户端、UDP 固定端口和物理引擎都位于该用户自己的内部 Docker 网络。

### 7.1 启动真正可见的 MuJoCo

终端 1 必须从图形桌面会话启动。下面的 `--gui` 会打开真实的 MuJoCo GLFW
窗口，`--detach` 让 physics 在关闭该终端后仍继续运行：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji-simulation"
source scripts/sim_user_profile.sh
scripts/run_mujoco_docker.sh --gui --detach
```

脚本默认使用 `--gpu auto`：本机优先选择 NVIDIA Container Runtime，否则使用
`/dev/dri`，不会主动禁用 GPU。本机 RTX PRO 6000 应走 NVIDIA。可以这样确认：

```bash
docker inspect "$TIANJI_MUJOCO_CONTAINER" \
  --format 'gpu={{json .HostConfig.DeviceRequests}} source={{index .Config.Labels "tianji.mujoco-twin.source"}}'
```

每个用户的网络、容器和 UDP 端口相互独立，但物理 GPU、显存和显示服务器仍是共享
资源；多人同时开原生 Viewer 时应使用各自桌面会话并协调显存/算力，而不是禁用 GPU。

终端 2 启动 Web console：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji-simulation"
source scripts/sim_user_profile.sh
scripts/sim_console_docker.sh --backend mujoco
```

此时应同时看到两种画面：

- 宿主桌面上的 MuJoCo 原生窗口，证明 physics/twin 确实已启动；
- 浏览器 Web 页面中的 Three.js 机器人，地址为 profile 输出的 `.2:8000`，例如
  Jason 使用 `http://172.31.11.2:8000`。

Web 默认连接该用户的 `.3` twin。MuJoCo 当前没有标定后的采集相机端点，因此
相机模式自动关闭，但机器人状态和控制仍会正常更新。

### 7.2 Chrome WebGL/GPU

Web 页面的 3D 在**宿主 Chrome** 中渲染，不在 Web Docker 容器中。给 Web
容器加 `--gpus` 不能修复 Chrome 的 WebGL。使用专用硬件加速浏览器启动器：

```bash
WORKSPACE="/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace"
cd "$WORKSPACE/tianji-simulation"
source scripts/sim_user_profile.sh

"$WORKSPACE/tianji_base/scripts/open_web_gpu.sh" \
  "http://$TIANJI_SIM_CONSOLE_IP:8000"
```

该脚本使用独立 Chrome profile，避免一个早已运行、带有旧 GPU 参数的 Chrome
进程忽略新参数。打开 `chrome://gpu`，确认 `WebGL` 为 `Hardware accelerated`，
renderer 为 NVIDIA。不要把软件渲染作为这台工作站的正常方案；`-cpu` 镜像 tag
只描述容器里的 Torch/采集依赖，不会禁用宿主 Chrome 或 MuJoCo 的 GPU。

如果仍失败，先完全退出该专用 Chrome（不是只关标签页），再运行脚本；显卡驱动
刚升级后，必要时重启电脑。

### 7.3 改代码是否需要 build

`sim_console_docker.sh` 使用完整的 `tianji-base-console:<version>-cpu` 依赖镜像，但实时挂载用户自己的 `tianji_base` 源码，所以修改 Web/Python 后重启 Web 容器即可看到变化，不需要主机 `.venv-urdf`。

注意：仿真 Web 以读写方式直接在 checkout 目录中运行（与真机
`real_web_dev.sh` 不同，没有 `.docker-state` 配置隔离层），所以在仿真页面里
保存的 `ready_pose.json`、presets、外参等会直接写进你的 `tianji_base`
checkout —— `git status` 出现这些 JSON 的改动属于预期，提交前请自行甄别。

`run_mujoco_docker.sh` 也默认把当前 `tianji-simulation` checkout 只读实时挂进
MuJoCo 容器。因此“修改 twin 代码就用私人 tag”是不准确的。正确规则如下：

这里的 **twin（数字孪生）代码**，就是 `tianji-simulation` 中模拟虚拟机器人
controller、UDP 协议、MuJoCo physics、scene 和 URDF 的代码；它不是
`tianji_base` 的 Web 页面。最常改的是 `marvin/`、`scripts/run_digital_twin.py` 和
`assets/marvin_urdf/`。

| 改动 | 要做什么 | 是否 build 镜像 |
|---|---|---:|
| `tianji_base/web/` 静态资源 | 浏览器强制刷新；必要时重启 Web | 否 |
| `tianji_base/*.py`、其他 Python 源码 | 停止并重新启动 Web | 否 |
| `tianji-simulation/marvin/**/*.py`、`scripts/run_digital_twin.py` | 停止并重新启动 twin | 否 |
| URDF、mesh、scene assets | 停止并重新启动 twin | 否 |
| requirements、Dockerfile、apt/system library、Python/MuJoCo 版本 | 构建个人环境 tag | **是** |

普通源码修改后的重启：

```bash
# Web/Python 改动
scripts/sim_console_docker.sh --stop
scripts/sim_console_docker.sh --backend mujoco

# twin/physics/URDF 改动
scripts/run_mujoco_docker.sh --stop
scripts/run_mujoco_docker.sh --gui --detach
```

只有依赖环境变化时才使用个人 tag。个人 tag 只是避免同机用户互相覆盖同名 tag，
不是权限隔离；同一系统 Docker daemon 的所有授权用户都能看到这些镜像。

```bash
# tianji_base 的依赖环境变化
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji_base"
BASE_DEV_IMAGE="tianji-base-console:0.1.0-dev-$(id -un)"
scripts/console_image_bundle.sh build full "$BASE_DEV_IMAGE"
export TIANJI_SIM_DOCKER_IMAGE="$BASE_DEV_IMAGE"

# MuJoCo 的 pip/apt/Dockerfile 变化
cd "../tianji-simulation"
export TIANJI_MUJOCO_IMAGE="tianji-mujoco-twin:0.1.0-dev-$(id -un)"
scripts/run_mujoco_docker.sh --build-only
scripts/run_mujoco_docker.sh --gui --detach
```

不要用 `docker exec pip install` 作为开发流程：运行容器可能没有 site-packages 写
权限，而且删除容器后依赖就消失。应修改 requirements/Dockerfile，构建个人环境
tag，并在验证后提交这些依赖文件。

停止顺序：

```bash
scripts/sim_console_docker.sh --stop
scripts/run_mujoco_docker.sh --stop
```

## 八、使用 Isaac 开发 Web/采集

多人 Isaac 并发依赖两个条件：

- 每个 controller 将 UDP `4729` 绑定到自己网桥的 `.1`，不能绑定 `0.0.0.0:4729`；
- 每个相机服务使用自己的 `127.0.0.1:187xx` 端口。

每个用户还需要可访问的 Isaac Sim 安装。其他用户不应默认依赖 `/home/jason` 下的安装；设置自己的或管理员提供的 `ISAACSIM_PYTHON_EXE`。

完成第六节的一次性网络创建后，在终端 1 启动 Isaac：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji-simulation"
source scripts/sim_user_profile.sh
# 本工作站现有的源码构建（run_isaac_twin.sh 的内置默认值）；如自装 Isaac 请改成自己的 python.sh：
export ISAACSIM_PYTHON_EXE=/home/jason/IsaacSim/_build/linux-x86_64/release/python.sh
scripts/run_isaac_twin.sh
```

profile 生效时，`run_isaac_twin.sh` 会强制使用已分配的 `--bind-ip` 和 `--camera-port`，并拒绝命令行覆盖，避免用户绕过隔离。

等 Isaac 报告相机 endpoint ready 后，在终端 2 启动 Web：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji-simulation"
source scripts/sim_user_profile.sh
scripts/sim_console_docker.sh --backend isaac
```

Web 只检查该用户的 `127.0.0.1:187xx`，并只把它代理到该用户网桥的 `.1:8765`。

不采集相机、只控制仿真机器人时：

```bash
# Isaac 终端
scripts/run_isaac_twin.sh --no-camera-server

# Web 终端
scripts/sim_console_docker.sh --backend isaac --camera-mode none
```

无 GUI 的直接启动方式：

```bash
"$ISAACSIM_PYTHON_EXE" scripts/run_digital_twin.py \
  --backend isaac --scene pickplace \
  --bind-ip "$TIANJI_SIM_BRIDGE_IP" \
  --camera-port "$TIANJI_ISAAC_CAMERA_PORT"
```

一个 twin 只能对应一个 Web SDK 客户端；虚拟 controller 只记住最近活跃的客户端。多个 Isaac 进程虽然网络端口已经隔离，仍会竞争 GPU 显存、显示会话和 asset cache，使用者必须协调机器容量。

停止时先在 Web 终端执行：

```bash
scripts/sim_console_docker.sh --stop
```

然后在对应 Isaac 终端按 `Ctrl-C`。wrapper 只清理与本次 Isaac invocation 匹配的相机代理，不会误停同一机器上其他用户的代理。

## 九、真实机器人 Web

完整步骤见 [tianji_base 真机 Web 中文指南](../../tianji_base/docs/REAL_ROBOT_WEB_ZH.md)。
本节把“个人源码开发”和“正式固定版本运行”明确分开。

### 9.1 真机没有“每人一个控制 IP”

真实机器人是单例资源：

- robot controller：`192.168.1.190:4729`；
- SDK 本地状态端口：UDP `4730`；
- 默认 Web：`127.0.0.1:8000`；
- remote teleoperation：UDP `34343`。

改变 Web 端口或给多个容器不同 macvlan IP，并不能让多人同时安全控制同一台机器人。

### 9.2 管理员一次性准备什么

日常开发不需要先手写 `/etc/tianji/*.env`。管理员只需完成可核验的事项：

1. 为被批准的真机操作员提供系统 Docker 权限；所有人使用同一个
   `unix:///var/run/docker.sock`。
2. 确保完整依赖环境镜像已存在：

   ```bash
   docker image inspect tianji-base-console:0.1.0-cpu
   ```

3. 明确宣布当前唯一真机操作员，并规定交接时间。
4. 确认物理急停、机器人工作区、USB/相机权限和网络正常。

真正的全机唯一策略已经写进 launcher：启动真机时，它会原子创建固定的
`tianji-base-real-singleton-lock`。另一用户、另一个 `--instance`，甚至上次遗留的
停止容器都会阻止新启动，并报告 owner UID。管理员不需要再让每位用户复制一段
抽象的锁脚本。

该锁只能约束这些新版 launcher。Docker 管理员仍可用 raw Docker 绕过，所以它是
多人协作保护，不是物理安全联锁。

### 9.3 日常真机 Web 开发：个人源码实时挂载

当前指定操作员进入自己的 `tianji_base`，直接运行：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji_base"

# 后台启动；默认关闭实体相机和 UDP 遥操作
scripts/real_web_dev.sh start

scripts/real_web_dev.sh status
scripts/real_web_dev.sh logs
```

然后用硬件加速 Chrome 打开真机页面：

```bash
scripts/open_web_gpu.sh http://127.0.0.1:8000
```

`real_web_dev.sh` 会把当前用户的整份 checkout 读写挂入容器。所选
`tianji-base-console:0.1.0-cpu` 镜像只提供 Python、LeRobot、native library 和
系统包；运行的 Python/Web 源码来自个人 checkout，而不是镜像中的旧快照。因此
每个用户可以开发自己的分支：

- 改 `web/` 静态资源：浏览器强制刷新，通常无需重启；
- 改 Python：`stop` 后重新 `start`，无需 build；
- 改 requirements/Dockerfile/system library：才需要 `build-env`。

```bash
# Python 修改后
scripts/real_web_dev.sh stop
scripts/real_web_dev.sh start

# 依赖环境修改后（默认生成 dev-uid<UID> 私人 tag）
scripts/real_web_dev.sh build-env
TIANJI_BASE_DEV_IMAGE="tianji-base-console:0.1.0-dev-uid$(id -u)" \
  scripts/real_web_dev.sh start
```

运行数据默认留在当前个人 checkout 的 `data/`；运行时可变配置留在
`.docker-state/<用户名>-dev/config/`，不会反写 Git 中的 JSON。注意
`ready_pose.json`、`ee_offset.json`、preset 和 camera extrinsics 会影响真实运动，
即使是个人开发配置也必须备份、review，并先在仿真验证。

默认的 `--no-cameras --no-teleop` 是有意的。确实需要实体 INU 相机时：

```bash
scripts/real_web_dev.sh start \
  --with-cameras /绝对路径/inu_camera_runtime
```

只有受监督的实验需要 UDP 遥操作时才显式添加 `--with-teleop`；必须先限制 UDP
`34343` 的来源并确认机器人工作区无人。相机、串口和真机仍只有当前 operator 能
占用。

### 9.4 正式固定版本运行（可选发布流程）

live-source 适合开发；复现实验或正式部署可以运行镜像中固定的应用快照。此时不用
`real_web_dev.sh`，也不要加 `--live-source`。最简单的固定版本启动方式是使用
确切 tag（TNAS registry pull 或 SSH 文件仓校验下载，见 10.3）：

```bash
scripts/base_console_docker.sh up --mode real \
  --instance real-main \
  --image tianji-base-console:0.1.0-cpu \
  --bind 127.0.0.1 --port 8000 \
  --data-dir /已准备的数据目录 \
  --config-dir /已准备的统一配置目录 \
  --no-cameras --no-teleop
```

版本可信度由 TNAS registry 的内容寻址（digest）或 `console_image_bundle.sh
pull-ssh` 的 SHA-256 校验保证（第十节）。**digest 固定
（`--image '192.168.3.38:5000/NAME@sha256:<64位摘要>'`）现在可用**。digest
必须**从 registry 取**（网页 `http://192.168.3.38:5001`，或对
`/v2/<名>/manifests/<tag>` 做 HEAD 看 `Docker-Content-Digest`）；不要抄本机
`docker image inspect` 显示的 RepoDigest——containerd 存储下未 push 的本地镜像
也会显示一个本地 digest，registry 对它返回 404。这是团队发布流程，不是每次改
Python 都要做的事。

### 9.5 只读 Viewer：“固定账号”到底是什么意思

Viewer 不需要一个叫 `viewer` 的特殊 Linux 账号。含义只是：容器记录了启动者
UID，为避免一个用户删除另一个用户的容器，应该由**启动它的同一账号**停止它。
有两种简单做法：

- 当前真机 operator 启动并负责停止 Viewer；或
- 团队想让 Viewer 跨 operator 长期运行时，选择一个管理员/服务账号维护它。

启动命令：

```bash
cd "/srv/robotics/shared/tianji/Workspace/$(id -un)_workspace/tianji_base"
scripts/base_console_docker.sh up --mode viewer \
  --instance real-team \
  --upstream http://127.0.0.1:8000 \
  --bind 127.0.0.1 --port 18080
```

`--port` 必须显式给出：launcher 的默认端口是 8000，会和真机控制台本身冲突。
旁观者打开 `http://127.0.0.1:18080`。nginx 只允许 GET/HEAD，拒绝控制、采集和
标定写操作，也不会启动第二个 SDK 客户端。同一启动账号停止：

```bash
scripts/base_console_docker.sh down --mode viewer --instance real-team
```

### 9.6 真机交接

当前操作员负责完成交接，下一名操作员不得强制删除仍可能控制机器人的容器：

1. 停止遥操作和运动，把机器人置于现场规定的安全状态。
2. 保存或放弃正在进行的采集 episode。
3. 在 Web 中 Release/Disconnect。
4. 从自己的 `tianji_base` 执行：

   ```bash
   scripts/real_web_dev.sh stop
   ```

5. 确认旧控制端和 lock 均已消失：

   ```bash
   docker ps -a --filter label=tianji.base-console.mode=real
   docker ps -a --filter name=tianji-base-real-singleton-lock
   ss -ltnp 'sport = :8000'
   ss -lunp 'sport = :4730'
   ss -lunp 'sport = :34343'
   pgrep -af 'marvin_web.py|base_console_docker'
   ```

如果状态不为空，由原 owner 检查并优雅停止；原 owner 不在时由管理员确认机器人
安全后处理。全部确认后再把 operator 身份交给下一人。

## 十、源码与镜像在哪里，怎样拉取和上传

### 10.1 Git 只管理源码

源码仓库位于局域网 TNAS（TerraMaster，`192.168.3.38`）的 Gitea。2026-07-19 起
`embodied_ai_institue` 组织已从旧云端 `95.169.4.84:3000` **完整迁移**（全部 5 个
仓库、全部分支和 tag）；旧云端即将下线，不要再向它 clone/push：

```text
http://192.168.3.38:3000/embodied_ai_institue/tianji-simulation.git
http://192.168.3.38:3000/embodied_ai_institue/tianji_base.git
# 另有 Qnbot-Teleoperation-Console、handbook、feishu-relay（私有）
# tailscale 网内也可用 http://100.74.70.31:3000/...
```

TNAS Gitea 已关闭自助注册。已建账号：`jason`（管理员）、`xuan`/`guangyu`/`haonan`
（developers 团队，组织内所有仓库读写），初始密码 `12345678`，首次登录强制修改。
工作站上 2026-07-19 之前的旧 checkout 已配好 `tnas` remote；建议
`git remote set-url origin http://192.168.3.38:3000/embodied_ai_institue/<仓库名>.git`
把 origin 切到 TNAS。新 clone 的 `origin` 直接就是 TNAS。

日常 `.py`、Web、URDF、脚本和文档改动使用标准 Git 分支、commit、push/pull。
这些操作不会上传 Docker 镜像。不要把密码或 token 写进脚本/文档。

### 10.2 本机有哪些镜像

当前开发版本的精确名称是：

| 用途 | 镜像 | 本机状态 |
|---|---|---|
| Web/LeRobot 完整依赖环境 | `tianji-base-console:0.1.0-cpu` | 已构建 |
| MuJoCo 依赖环境 | `tianji-mujoco-twin:0.1.0-cpu` | 已构建 |
| 只读 Viewer proxy | `nginx:1.29-alpine` | 已缓存（2026-07-19 pull），并已推送 TNAS registry 备份 |

```bash
docker image inspect tianji-base-console:0.1.0-cpu
docker image inspect tianji-mujoco-twin:0.1.0-cpu
docker image ls 'tianji-*'
```

仿真 Web 必须使用 `full` base image；`lite` 不包含 LeRobot，不能替代。tag 中的
`-cpu` 表示 base 的 Torch/collector 没有 CUDA 依赖，不表示关闭宿主 Chrome WebGL，
也不阻止 MuJoCo launcher 把 NVIDIA GPU 传进容器。

同一台 PC 的用户共享系统 Docker daemon，所以镜像 build 一次后全机可见，不需要
每个用户互相上传/下载。个人 tag 是防止误覆盖的命名约定，不是访问控制。

### 10.3 镜像分发：TNAS Registry（主）与 SSH 文件仓（备份）

自 2026-07-19 起，TNAS 上运行了一个真正的 OCI registry（`registry:3`，自签 TLS，
存储在 NAS `/Volume1/docker/registry`）：

```text
https://192.168.3.38:5000
```

**每台客户端机器一次性信任自签证书**（证书已入库
`jason_isaac/docker/tnas-registry-ca.crt`，不含私钥，可放心分发；无需重启 Docker）：

```bash
sudo mkdir -p /etc/docker/certs.d/192.168.3.38:5000
sudo cp jason_isaac/docker/tnas-registry-ca.crt /etc/docker/certs.d/192.168.3.38:5000/ca.crt
```

**发布**（tag 前缀 registry 地址再 push）：

```bash
docker tag tianji-base-console:0.1.0-cpu 192.168.3.38:5000/tianji-base-console:0.1.0-cpu
docker push 192.168.3.38:5000/tianji-base-console:0.1.0-cpu
```

**另一台机器获取**（pull 后打回 launcher 期望的短名）：

```bash
docker pull 192.168.3.38:5000/tianji-base-console:0.1.0-cpu
docker tag 192.168.3.38:5000/tianji-base-console:0.1.0-cpu tianji-base-console:0.1.0-cpu
```

第 9.4 节的 `--image 'REGISTRY/NAME@sha256:…'` digest 固定流程现在可用了
（digest 从 registry 网页/manifest HEAD 取，勿抄本机 inspect 的本地 digest）。

**可视化浏览**：浏览器打开 `http://192.168.3.38:5001`（registry 网页 UI，
可查看仓库/tag/digest/分层大小，并可删除废弃 tag）。

#### 旧 SSH 文件仓（已弃用，将随云端下线）

2026-07-19 之前镜像通过云端 SSH 文件仓（`root@95.169.4.84:/srv/tianji-images/`）
以 `console_image_bundle.sh push-ssh/pull-ssh` 分发。该服务器即将下线，此通道
**不要再用于新发布**；一切镜像分发走上面的 TNAS registry。
`console_image_bundle.sh` 的 `export/import` 子命令仍可用于离线 U 盘搬运
（自动 `docker save`、压缩、SHA-256 校验）。

### 10.4 推荐发布顺序

1. 普通源码修改：仿真测试，Git commit/push；不上传镜像。
2. 依赖变化：修改并提交 requirements/Dockerfile，构建个人 tag，完成 smoke test。
3. 依赖环境稳定后：更新版本、构建共享 release tag，`docker push` 到 TNAS
   registry。
4. 另一台机器 clone 对应 Git revision（TNAS Gitea），`docker pull` 匹配的环境镜像。

## 十一、远程浏览器访问

仿真 Web 的 `.2` 地址主要供 Docker 主机本地浏览器访问。远程电脑应使用 SSH tunnel，不要把控制 API 直接发布到局域网。例如 Jason：

```bash
ssh -N -L 8011:172.31.11.2:8000 jason@192.168.3.4
```

然后在远程电脑打开 `http://127.0.0.1:8011`。其他用户选择不同的本地 tunnel 端口。

远程观察真机时只转发只读 Viewer：

```bash
ssh -N -L 18080:127.0.0.1:18080 <用户>@192.168.3.4
```

不要把真机控制端 `127.0.0.1:8000` 转发给普通旁观者。

## 十二、状态检查与清理

仿真终端先 source profile：

```bash
source scripts/sim_user_profile.sh

docker network inspect "$TIANJI_SIM_DOCKER_NETWORK"
docker ps --filter "name=$TIANJI_SIM_INSTANCE"
curl --noproxy '*' --fail \
  "http://$TIANJI_SIM_CONSOLE_IP:8000/api/health"
```

标准清理：

```bash
scripts/sim_console_docker.sh --stop
scripts/run_mujoco_docker.sh --stop  # 仅当该 profile 使用过 MuJoCo
```

不要输入其他用户的容器名，不要 source 其他用户复制来的变量，也不要日常删除已分配网络。launcher 会检查 owner UID；Docker 用户仍可用 raw Docker 绕过，所以操作规范仍然必要。

旧 launcher 创建的容器没有 owner UID label，新脚本会故意拒绝删除。实际 owner 或管理员应先检查 mounts、labels 和进程状态，确认安全后再用 Docker 做一次性迁移清理，不能仅凭容器名直接删除。

旧的 `marvin-web-sim` / `172.30.0.2` 早于本 profile，当前仍由其他账号使用。迁移必须安排维护窗口，不得擅自停止或删除。

## 十三、常见故障

| 现象 | 原因与处理 |
|---|---|
| launcher 使用 `marvin-sim-net` 或 `172.30.0.2` | 当前终端没有 source `sim_user_profile.sh`。 |
| profile 提示账号没有 allocation | 该 Unix 用户不在固定表中，请管理员新增 slot。 |
| Docker Root 位于 home，或 Docker 要求 TLS 证书 | 重新 source profile；它会选择 `/var/run/docker.sock` 并清理 TLS 环境变量。 |
| `ubuntu` 无法访问 Docker socket | 当前账号尚未获得 Docker 权限；不要改用 sudo，请管理员审批。 |
| Isaac 报 `cannot bind UDP :4729` | 个人网桥未创建、已有该用户 twin，或仍存在绑定 `0.0.0.0:4729` 的旧进程。 |
| Isaac 提示 assigned bridge address 不存在 | 按第六节创建个人 internal network。 |
| Isaac 相机健康检查失败 | 在同一个已 source 的终端检查 `curl http://127.0.0.1:$TIANJI_ISAAC_CAMERA_PORT/v1/health`。 |
| MuJoCo physics 在跑但没有窗口 | 启动命令漏了 `--gui`；从有 `DISPLAY` 的图形桌面终端执行 `scripts/run_mujoco_docker.sh --gui --detach`。 |
| MuJoCo 报 NVIDIA/GLFW/X11 错误 | 先运行 `nvidia-smi` 和 `docker info`，确认 NVIDIA runtime；检查 `DISPLAY` 与 `/tmp/.X11-unix`，再用 `--gpu nvidia` 获取明确错误。不要改成全局禁用 GPU。 |
| Chrome 显示 “WebGL 不可用” / `Error creating WebGL context` | WebGL 属于宿主浏览器。运行 `tianji_base/scripts/open_web_gpu.sh <URL>`，并在 `chrome://gpu` 确认 hardware accelerated；不要给 Web 容器乱加 GPU，也不要把软件渲染当正常方案。 |
| 修改 `.py` 后页面仍是旧行为 | Python 进程不会热重载；按对应流程 stop/start。live mount 的含义是无需 build，不是所有进程自动 reload。 |
| 个人依赖镜像不存在时 launcher 尝试 pull | 自定义 tag 首次必须先 `build-env` 或 `--build-only`；本机没有配置自动提供私人 tag 的 registry。 |
| `unmanaged container` / owner mismatch | 容器属于旧 launcher 或其他用户。不要强删，先核对 profile 和 owner。 |
| 修改 Web 后另一个会话也发生变化 | 多人共享了可写 `tianji_base`；立即迁移到各自 checkout。 |
| 真机 SDK 或遥操作冲突 | 可能有多个 host-direct 控制进程；停止操作并按真机交接流程排查。 |
| 留下 `tianji-base-real-singleton-lock` | 上一次真机 lease 未正常 `down`。应由原 owner 执行对应 down；原 owner 不可用时由管理员检查后处理。 |

## 十四、安全边界

内部网络可以隔离固定 UDP 端口，并防止仿真容器意外路由到真机 LAN，但不能提供身份认证：

- 主机本地用户仍可能访问其他 Docker bridge IP；
- Web 控制 API 当前没有登录/RBAC；
- Docker 用户组成员可以查看、停止或替换任意容器，近似拥有 root 权限；
- owner label 和 singleton lock 只能降低误操作，不是强制权限边界；
- 物理急停、现场安全距离和机器人操作规程始终优先。

如果需要对不互信用户进行真正隔离，应使用独立主机/VM、独立 Docker daemon、网络 ACL 和带认证的网关。不得把本手册的用户名、IP 分配或 Docker label 当成机器人安全认证系统。
