# Drone Manager

`drone_manager` 是机载电脑本地运行管理系统。它通过受白名单约束的 user systemd service 管理飞控连接、v2.1 Hub bridge、VINS 外部视觉、仿真、旧页面和自身；不包含飞行动作，也不能执行任意 Shell 命令。

管理网页监听 `0.0.0.0:8090`，同一热点/局域网内的手机可直接打开 `http://<机载电脑IP>:8090`。**页面与 API 没有认证**，只适合可信内网；需要跨网访问时优先用 SSH 端口转发，不要映射到公网。

## 安装与日常使用

```bash
cd ~/drone_ws
./drone_manager/scripts/install
./drone_manager/scripts/drone-manager status
```

安装会登记 user units、启用管理页，并选择“实机飞控连接”和“实机 v2.1 Hub 连接”为下次开机自动启动项。它**不会**在安装时启动飞控。使服务在未登录桌面前也能开机运行，需要额外执行一次：

```bash
./drone_manager/scripts/install --enable-linger
```

打开 `http://127.0.0.1:8090`（或局域网内的 `http://<机载电脑IP>:8090`）后，可启动、停止、重启服务、查看日志和设置自动启动。

## CLI

```bash
./drone_manager/scripts/drone-manager list
./drone_manager/scripts/drone-manager status hardware
./drone_manager/scripts/drone-manager start hardware
./drone_manager/scripts/drone-manager restart v1_hardware
./drone_manager/scripts/drone-manager start vins_hardware
./drone_manager/scripts/drone-manager status vins_hardware
./drone_manager/scripts/drone-manager logs hardware
./drone_manager/scripts/drone-manager autostart off
./drone_manager/scripts/drone-manager autostart on hardware
./drone_manager/scripts/drone-manager legacy list
```

强制结束服务必须显式确认：

```bash
./drone_manager/scripts/drone-manager force-stop hardware --confirm 'FORCE STOP hardware'
```

这会结束该 service cgroup 内的全部子进程，例如 MAVSDK Server；它不会按名称模糊匹配系统其他进程。

## 自动启动与取消

“总开关”控制 `drone-autostart.target`。单项自动启动通过其 own unit 的 enable 状态保存；总开关关闭时保留选择，但下次开机不启动它们。

```bash
# 下次开机不启动任何已选择的任务；当前运行任务不受影响
./drone_manager/scripts/drone-manager autostart off

# 恢复下次开机启动已选择任务
./drone_manager/scripts/drone-manager autostart on

# 取消某个任务的开机启动
./drone_manager/scripts/drone-manager autostart off v1_hardware
```

## 安全边界

- Manager 不会自动取得控制权、解锁、起飞、降落或重启飞控。
- SITL 和深度相机仿真永远不允许设为开机启动。
- 网页/API 只接受 `tasks.json` 登记的固定 task ID 和固定操作。
- “遗留进程”只显示当前用户、`~/drone_ws` 路径内且带明确旧启动器标志的进程。
- 旧 root 级 `drone-web.service` 不会被 Manager 自动删除或停止。确认新方案稳定后，再按 [迁移说明](../docs/机载电脑管理台.md) 手动移除。
