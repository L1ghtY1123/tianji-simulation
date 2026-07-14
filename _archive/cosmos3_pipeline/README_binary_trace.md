# Tianji 二值轨迹追踪共享入口

## 直接运行

```bash
cd /home/xuan/shared/tianji/仿真用
./run_cosmos3_binary_trace.sh
```

无参数时默认：

- 使用同目录的 `Marvin_M6_Robotiq.usd`；
- 使用 `traces/franka_eef_trace_batch10_latest*.npz` 的 10 条 Franka EE 轨迹；
- 按 `trace.action[-1] > 0.5` 将夹爪严格二值化为 `0/1`；
- 使用已验证的 Tianji EE 90° 旋转、偏移和 legacy-DLS IK 配置；
- 检测 `127.0.0.1:18010` 的 Cosmos3 MIDTRAIN 后端，未启动时自动启动；
- 生成 10 个 RoboLab 原始四视角视频，以及 10 个 `_2x2.mp4`，正常共 20 个文件。

视频输出：

```text
/home/xuan/shared/tianji/仿真用/robolab_videos/<run-name>/
```

日志、诊断、运行时 USD、完整性报告和状态：

```text
/home/xuan/shared/tianji/仿真用/runs/<run-name>/
```

## 指定 USD

路径可以是绝对路径，也可以相对此目录：

```bash
./run_cosmos3_binary_trace.sh --usd ./another_model.usd
```

默认的 `auto` 模式从源 USD 生成本次运行专用副本，不修改源文件。处理流程是：

1. 将嵌套在刚体 Link7 下的左右 Robotiq 移到 articulation 根，并重写 joint targets；
2. 保留源 USD 的相机参数、相机/夹爪世界位姿和 mimic 属性；
3. 仅移除与 PhysX mimic 重复约束的 follower angular drive。

RoboLab sensor 使用以下三条相机路径：

```text
/Marvin_M6_Robotiq/Link7_R/TCP_Link_R/TianjiCamera_1
/Marvin_M6_Robotiq/Link7_L/TCP_Link_L/TianjiCamera_2
/Marvin_M6_Robotiq/Link_Base/TianjiCamera_3
```

如果传入的是已经平铺、但缺少上述相机/TCP 的资产，自动模式会从同目录默认 `Marvin_M6_Robotiq.usd` 将 `TCP_Link_L/R` 和三台相机复制到本次运行副本，并验证三台相机的世界位姿一致。源文件仍不修改。当前 `Marvin_M6_Robotiq_RDT2.usd` 就按此方式兼容，因此可以直接运行：

```bash
./run_cosmos3_binary_trace.sh --usd Marvin_M6_Robotiq_RDT2.usd
```

若希望某个无相机 USD 完全不注入 sensor，且确认它本身已兼容 runner，可显式使用 viewport：

```bash
./run_cosmos3_binary_trace.sh \
  --usd ./camera_less_compatible.usd \
  --direct-usd \
  --video-mode viewport
```

原始 `Marvin_M6_Robotiq.usd` 含嵌套 rigid body，不能与 `--direct-usd` 一起使用。

## 常用参数

```bash
# 单环境冒烟测试
./run_cosmos3_binary_trace.sh --num-envs 1

# 自定义输出名
./run_cosmos3_binary_trace.sh --output-name my_binary_trace_test

# 纯 replay 不需要访问模型后端，可跳过后端检测/启动
./run_cosmos3_binary_trace.sh --no-backend

# 只检查参数与输入文件，不启动后端或仿真
./run_cosmos3_binary_trace.sh --dry-run

# 查看全部参数
./run_cosmos3_binary_trace.sh --help
```

## 后端检测与自动启动

```bash
# 健康检查
./check_cosmos3_backend.sh --port 18010

# 未启动时自动启动，健康时直接复用
./ensure_cosmos3_backend.sh ensure --port 18010

# 查看状态
./ensure_cosmos3_backend.sh status --port 18010

# 仅停止由 ensure 脚本记录并验证过的进程
./ensure_cosmos3_backend.sh stop --port 18010
```

后端使用完整 Cosmos3-Nano checkpoint 和 MIDTRAIN 10D 服务。日志、PID、锁和启动配置位于 `.runtime/cosmos3_backend_18010/`。

二值 trace replay 本身是 no-server client，只读取已保存 NPZ；默认启动后端是为了共享入口满足“后端未开时主动开启”的要求。若只是 replay，可用 `--no-backend` 节省显存。

## 完整性判定

入口不会把“任务判定为 false”误当成程序失败；它检查的是实验是否完整执行：

- 10 个环境各自都有 `final_step=218` 的任务日志；
- `episode_results.jsonl` 完整覆盖全部环境；
- 每个 diagnostics NPZ 通过 CRC，关键数组第一维均为 218；
- 日志没有 Python traceback、线性代数崩溃或进程崩溃标记；
- 所有复制及 2×2 转码后的视频均能完整解码。

结果记录在：

```text
runs/<run-name>/completion_validation.json
runs/<run-name>/completion_validation.log
runs/<run-name>/video_validation.log
runs/<run-name>/status.txt
```

## 权限与并发

- `/srv/robotics/shared/tianji/仿真用` 与 `/home/xuan/shared/tianji/仿真用` 是同一目录；
- 运行账户需属于 `robotics` 与 `docker` 组，并能使用 NVIDIA Docker runtime；
- 同一时间只允许一个共享 Tianji 仿真实验；可用 `--wait-lock SECONDS` 等待；
- 脚本不会覆盖同名 RoboLab、`runs/` 或 `robolab_videos/` 结果。

## 返回码

- `0`：218 步实验、元数据与视频验证完成；
- `64`：参数错误；
- `66`：USD 或 trace 缺失；
- `69`：USD 不兼容或依赖不可用；
- `70`：runner 返回异常、出现 fatal 日志或 218 步验证失败；
- `73`：输出名冲突；
- `74`：日志、视频复制、转码或解码失败；
- `75`：并发锁繁忙或等待超时。
