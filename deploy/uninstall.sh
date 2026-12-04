#!/usr/bin/env bash
# 卸载底盘底座开机服务, 恢复到无 kaiser 单元状态。
set -euo pipefail
PRIV=(sudo)
"${PRIV[@]}" systemctl disable --now kaiser-base.target kaiser-chassis.service kaiser-ekf.service 2>/dev/null || true
"${PRIV[@]}" rm -f /etc/systemd/system/kaiser-chassis.service \
                   /etc/systemd/system/kaiser-ekf.service \
                   /etc/systemd/system/kaiser-base.target
"${PRIV[@]}" rm -f /usr/local/bin/kaiser-ros-launch
"${PRIV[@]}" systemctl daemon-reload
"${PRIV[@]}" systemctl reset-failed 2>/dev/null || true
echo "已卸载 kaiser 开机服务。"
