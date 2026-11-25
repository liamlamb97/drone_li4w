#!/usr/bin/env bash
# Sinh lại mô hình từ params.yaml rồi chạy bài kiểm tra mô hình (không giao diện).
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
python3 sim/tools/gen_model.py
python3 sim/tools/check_model.py
