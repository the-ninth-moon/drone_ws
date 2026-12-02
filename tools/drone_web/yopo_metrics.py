"""Pure helpers for the YOPO diagnostics panel (no ROS imports)."""

from __future__ import annotations

FRESH_S = 1.0
CMD_FRESH_S = 0.5


def stack_verdict(
    *,
    yopo_trackable=True,
    yopo_age_s=None,
    goal_age_s=None,
    odom_age_s=None,
    depth_age_s=None,
    cmd_age_s=None,
):
    """Describe where the YOPO stack currently is.

    Returns ``(level, text)`` with level one of ``off``/``no_depth``/``no_odom``/
    ``no_yopo``/``no_goal``/``controlling``/``waiting_cmd``.

    Checks run in the order that actually blocks autonomy: nothing running, no
    depth (the usual hardware gap), no odometry relay, the policy node not
    publishing, no operator goal, then output.  ``yopo_trackable`` is False when
    the page started without the YOPO workspace, in which case the policy-node
    check is skipped instead of reporting a false negative.
    """
    if odom_age_s is None and depth_age_s is None and yopo_age_s is None:
        return "off", "YOPO 栈未运行（没有深度、里程计或策略输出）"
    if depth_age_s is None or depth_age_s > FRESH_S:
        return "no_depth", "YOPO 在跑，但 /depth_image 没有数据"
    if odom_age_s is None or odom_age_s > FRESH_S:
        return "no_odom", "YOPO 在跑，但 /sim/odom 没有数据（桥接未转发）"
    if yopo_trackable and (yopo_age_s is None or yopo_age_s > FRESH_S):
        return "no_yopo", "深度与里程计正常，但 YOPO 没有输出 /so3_control/pos_cmd"
    if goal_age_s is None:
        return "no_goal", "YOPO 就绪，等待目标点（点地图）"
    if cmd_age_s is not None and cmd_age_s <= CMD_FRESH_S:
        return "controlling", "YOPO 正在输出 /drone/cmd_vel"
    return "waiting_cmd", "已收到目标，等待 YOPO 输出控制"