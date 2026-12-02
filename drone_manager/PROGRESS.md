# Drone Manager 实施记录

## P0 — 盘点（完成）

- 发现实机入口 `run_hardware.sh`、V1 实机/仿真 bridge、SITL、深度相机 SITL、旧 `drone_web.sh` 与多个旧停止/自动启动脚本。
- 发现旧 root 级 `drone-web.service` 已安装，但目前 `disabled` 且 `inactive`；未对它执行停止或删除。
- 旧 `start_fly_hardware_with_web.sh`、`stop_fly_hardware_with_web.sh`、`stop_sim.sh` 使用 `pkill -f`，已登记为弃用项，不作为新控制机制。

## P1 — 任务模型与 CLI（完成）

- `config/tasks.json` 是唯一任务白名单；任务只有固定 service unit，不接受网页传入命令。
- 添加 CLI：状态、启停、重启、日志、全局/单项自动启动、遗留进程扫描、受确认保护的强制结束。

## P2 — systemd 自动启动（完成，待部署激活）

- 添加所有 user unit 与 `drone-autostart.target`。
- 实机飞控与 v2.1 Hub bridge 被选为默认开机任务；SITL 永远不能设为开机启动。
- `scripts/install` 会安装 unit、启用 Manager 与自动启动选择，但不会立刻启动飞控。未登录前开机运行还需要 user lingering。

## P3 — 本地 API（完成）

- 标准库 HTTP 服务绑定 `127.0.0.1:8090`。
- 仅允许固定 task 操作；强制结束和遗留进程结束均要求精确确认字符串。

## P4 — 网页管理台（完成）

- 提供服务状态、PID、日志、启停、重启、自动启动开关、强制结束和遗留进程清理页面。
- 页面与 CLI 共享 task 配置；两者都不是唯一控制入口。

## P5 — 整理与验证（完成）

- Python 配置检查、6 个单元测试、Shell 语法、systemd unit 静态校验均通过。
- 已安装 user units，启用 `drone-manager.service`、`drone-autostart.target`、实机飞控和实机 V1 bridge 的下次开机选择；安装过程没有启动飞控或 bridge。
- `nvidia` 的 lingering 已启用；管理页在 `127.0.0.1:8090` 运行，API、CLI、静态页面和遗留进程扫描已实际验证。
- 未执行重启或手动启动 `drone-autostart.target`：该操作会真实连接飞控并向远程 Hub 上报遥测。配置已完成，下一次正常重启是最终的真实冷启动验证。
- 旧脚本暂保留为兼容/迁移项，待新 user service 在真实开机流程验证后再移除。
