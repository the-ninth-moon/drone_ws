# PX4 SITL 计划

## 连接方式

SITL 通过 PX4 内部的 MAVLink UDP 端点与 `drone_px4_node` 通信。连接 URI 必须放在
`drone_bringup/config/sitl.yaml`，由启动器传给节点，不能写死在 C++ 代码中。

```text
PX4 SITL ── MAVLink UDP ──> drone_px4_node（MAVSDK）
```

端口以当前 PX4 SITL 启动配置为准；示例端口只能作为参数默认值，启动时必须在日志中
打印实际使用的 URI。

## 目标启动流程

```bash
./run_sim.sh
```

启动器需要做到：

1. 启动 PX4 SITL；
2. 等待 MAVLink UDP 端点可用；
3. 启动 `drone_px4_node`；
4. 等待 `/drone/state.connected` 变为 `true`；
5. 根据参数决定是否启动 WASD CLI；
6. 任一子进程退出时，按依赖顺序停止其余进程。

## 最小验收流程

```text
连接确认
  -> 解锁
  -> 起飞
  -> 发布前向速度
  -> 发布偏航速度
  -> 停止速度命令
  -> 降落
  -> 上锁
```

测试必须同时观察 `/drone/state`、`/drone/telemetry/odometry` 和节点连接日志。
停止速度发布后，节点应在 watchdog 周期内发送零速度；降落命令不能被过期的
Offboard 设定点覆盖。

## 常见诊断顺序

1. PX4 SITL 是否仍在运行；
2. SITL 配置中的 MAVLink 端口与 `sitl.yaml` 是否一致；
3. `drone_px4_node` 是否打印连接成功或重连信息；
4. `/drone/state.connected` 是否为 `true`；
5. 遥测话题是否持续更新；
6. 最后才检查 CLI 或 YOPO 的命令发布。
