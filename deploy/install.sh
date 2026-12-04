#!/usr/bin/env bash
# 安装底盘底座开机服务: kaiser-chassis + kaiser-ekf, 由 kaiser-base.target 拉起。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PRIV=(sudo)

"${PRIV[@]}" install -Dm755 "$HERE/bin/kaiser-ros-launch" /usr/local/bin/kaiser-ros-launch
"${PRIV[@]}" install -Dm644 "$HERE/systemd/kaiser-chassis.service" /etc/systemd/system/kaiser-chassis.service
"${PRIV[@]}" install -Dm644 "$HERE/systemd/kaiser-ekf.service"     /etc/systemd/system/kaiser-ekf.service
"${PRIV[@]}" install -Dm644 "$HERE/systemd/kaiser-base.target"     /etc/systemd/system/kaiser-base.target
"${PRIV[@]}" systemctl daemon-reload
"${PRIV[@]}" systemctl enable kaiser-base.target

echo "已安装并设置开机自启(kaiser-base.target)。"
echo "立即启动:  sudo systemctl start kaiser-base.target"
echo "查看状态:  systemctl status kaiser-chassis.service kaiser-ekf.service"
