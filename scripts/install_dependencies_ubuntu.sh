#!/usr/bin/env bash

# 安装 Terra SDK 在 Ubuntu/Debian 上原生编译所需的依赖。
set -euo pipefail

sudo apt update
sudo apt install -y build-essential cmake ninja-build pkg-config libusb-1.0-0-dev
