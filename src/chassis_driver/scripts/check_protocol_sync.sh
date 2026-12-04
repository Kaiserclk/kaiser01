#!/usr/bin/env bash
# 校验 third_party/rrc_protocol 里的帧协议代码与固件仓库是否一致。
#
#   ./scripts/check_protocol_sync.sh [固件仓库路径]
#
# 默认路径: $RRC_FIRMWARE, 否则 ~/controller_board/firmware
set -euo pipefail

FW="${1:-${RRC_FIRMWARE:-$HOME/controller_board/firmware}}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENDOR="$HERE/third_party/rrc_protocol"

die() { echo "✗ $*" >&2; exit 1; }

[ -d "$FW" ] || die "固件目录不存在: $FW"

rc=0
for f in protocol.h protocol.c; do
    if ! cmp -s "$FW/include/$f" "$VENDOR/$f" 2>/dev/null \
       && ! cmp -s "$FW/src/$f" "$VENDOR/$f" 2>/dev/null; then
        echo "✗ $f 与固件不一致" >&2
        rc=1
    else
        echo "✓ $f 同步"
    fi
done

if [ $rc -ne 0 ]; then
    echo "" >&2
    echo "同步命令:" >&2
    echo "  cp $FW/include/protocol.h $FW/src/protocol.c $VENDOR/" >&2
    echo "" >&2
    echo "注意: 如果固件改了负载格式, 除同步外还要更新 board_client.cpp 的解码。" >&2
fi
exit $rc