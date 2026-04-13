#!/bin/bash
# 设置环境变量解决rviz2的libGL错误 (rockchip平台)

export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
export LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libGLESv2.so

echo "环境变量已设置:"
echo "  LIBGL_ALWAYS_SOFTWARE=$LIBGL_ALWAYS_SOFTWARE"
echo "  QT_QPA_PLATFORM=$QT_QPA_PLATFORM"
echo "  LD_PRELOAD=$LD_PRELOAD"
