#!/usr/bin/env bash

# 安装 Terra USB 设备权限规则，并将当前用户加入 USB 和串口访问组。
set -euo pipefail

script_directory="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sdk_root_directory="$(cd "${script_directory}/.." && pwd)"

sudo install -m 0644 "${sdk_root_directory}/udev/99-terra-usb.rules" /etc/udev/rules.d/99-terra-usb.rules
sudo groupadd -f plugdev
sudo usermod -aG plugdev,dialout "${USER}"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb

echo "规则已安装。请重新登录并重新插拔 USB 设备后再运行 Terra SDK。"
