# 虚拟控制器的轨迹跟随

PLN/CPointSet 上传点的间隔仍为 20 ms。虚拟控制器在自身约 1 kHz 的循环中，用相邻
关节点和中心差分斜率生成三次 Hermite 位置参考，同时从同一条曲线计算速度参考。
每个原始点都保留；起止速度为零，内部节点的速度连续，播放时长为 `(N-1)*20 ms`。
停止命令立即取消播放，保持最后一个参考位置并将参考速度置零。

这修复了原来每 20 ms 保持位置、却同时给 PD 控制器非零参考速度造成的周期性力矩脉冲。
PD 增益、力矩限制和物理步长不变。MuJoCo 和 Isaac 使用同一虚拟控制器；真实控制器的
协议和执行实现不受本仓库改动影响。

cuRobo 服务原有的五次 Hermite 时间伸长仍在规划端完成，本层不改变上传点数或倍率，
也不添加 50 Hz 时间补偿。这里仅重建虚拟伺服在两个收到的点之间跟随的参考信号。

离线验证（不启动 UDP 服务）：

```bash
python -m unittest discover -s test -p test_trajectory_reference.py
python -m unittest discover -s test -p test_mujoco_grasp_reference.py
```

第二项用保存的 121 个抓取指令点，在完整机器人 MuJoCo 模型中固定另一臂复放，
检查速度跟随误差和力矩饱和；它不代表真机实测，也不验证物体接触后的抓取效果。
