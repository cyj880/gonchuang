#!/bin/bash
# vision_service_start.sh —— systemd 服务 logistics-vision.service 的启动入口
#
# 做三件事：读运行参数 →（带窗口时）等桌面显示可用 → 启动主程序。
# 开机拉起、日志、启停、退出后不重启，都由 systemd 管，见 logistics-vision.service。
# 相机、串口打不开时主程序自己会每秒重试，所以这里不等设备。
#
# 等待的原因：服务比桌面先起来，带窗口时必须等 X 显示能连上再启动，
# 否则主程序建窗口会直接抛异常退出。
set -eu

HERE="$(cd "$(dirname "$0")" && pwd)"
WAIT_DISPLAY_S="${WAIT_DISPLAY_S:-120}"

# shellcheck disable=SC1091
. "$HERE/vision_service.env"              # 读入 VISION_WINDOW（1 带窗口，0 不带）
cd "$HERE/../vision_scripts"

args=()
case "$VISION_WINDOW" in
    1)
        # 带窗口：必须等 X 显示能连上再启动，否则主程序建窗口会直接抛异常退出
        args+=(--display)
        for ((i = 0; i < WAIT_DISPLAY_S; i++)); do
            xset q >/dev/null 2>&1 && break
            sleep 1
        done
        if ! xset q >/dev/null 2>&1; then
            echo "[vision][错误] 等了 ${WAIT_DISPLAY_S} 秒，桌面显示仍不可用，放弃启动。" >&2
            echo "[vision] 桌面正常后会自动启动；急着用可以把 vision_service.env 里的" >&2
            echo "[vision] VISION_WINDOW 改成 0（不带窗口），再 sudo systemctl restart logistics-vision" >&2
            exit 1
        fi
        ;;
    0)
        # 不带窗口：什么都不等，直接启动
        ;;
    *)
        echo "[vision][错误] vision_service.env 里的 VISION_WINDOW 只能是 1（带窗口）" >&2
        echo "[vision] 或 0（不带窗口），现在写的是“${VISION_WINDOW}”，请改好后重新启动服务。" >&2
        exit 1
        ;;
esac

exec /usr/bin/python3 -u logistics_vision_main.py \
    --device cam1 --qr-device cam2 --start-mode raw "${args[@]}"
