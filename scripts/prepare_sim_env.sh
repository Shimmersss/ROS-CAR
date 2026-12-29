#!/usr/bin/env bash
# Mac host dependencies for Webots. Never start the VM, Webots or any ROS nodes.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/sim_environment.sh

usage() {
    cat <<'HELP'
scripts/prepare_sim_env.sh [--check | --prepare] [--all]
  --check     检查当前场地依赖（默认），不下载或安装。用断网、只读临时容器核对镜像。
  --prepare   补齐本地 .venv 和缺失的镜像。首次构建需联网并占用数 GB 磁盘。
  --all       同时包含走廊仿真的定位镜像 roscar-webots:humble。
请先安装 Webots R2025a 和 Python 3.12，启动本机 Docker（如 Colima）。
可用 WEBOTS_APP 指定 .app 路径，用 PYTHON 指定创建 .venv 的 Python 3.12。
HELP
}

mode=
all=false
for arg in "$@"; do
    case "$arg" in
        --check|--prepare)
            if [[ -n $mode && $mode != "$arg" ]]; then usage >&2; exit 2; fi
            mode=$arg ;;
        --all) all=true ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done

check_python() {
    [[ -x .venv/bin/python ]] || return 1
    .venv/bin/python -IB - <<'PY'
import sys
import numpy
import PIL.Image
import yaml
print(f"Python {sys.version.split()[0]}, NumPy {numpy.__version__}, Pillow {PIL.__version__}, PyYAML {yaml.__version__}")
PY
}

prepare_python() {
    if [[ ! -e .venv && ! -L .venv ]]; then
        local python="${PYTHON:-python3.12}"
        if [[ -z ${PYTHON:-} ]] && ! command -v python3.12 >/dev/null && command -v uv >/dev/null; then
            python=$(uv python find --system --no-python-downloads 3.12)
        fi
        if ! "$python" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 12))'; then
            echo '请安装 Python 3.12，或设置 PYTHON=/path/to/python3.12。' >&2
            exit 1
        fi
        "$python" -m venv .venv
    fi
    if [[ ! -x .venv/bin/python || ! -f .venv/pyvenv.cfg ]]; then
        echo '.venv 不是可用的虚拟环境，请先检查原目录。' >&2
        exit 1
    fi
    if command -v uv >/dev/null; then
        uv pip install --python .venv/bin/python --only-binary :all: -r simulation/requirements.txt
    else
        .venv/bin/python -m pip install --only-binary :all: -r simulation/requirements.txt
    fi
}

image_exists() {
    docker image inspect "$1" >/dev/null 2>&1
}

check_image() {
    # Probe only the local image, without starting its default command or mounting the checkout.
    docker run --rm --pull=never --network none --read-only --entrypoint /bin/bash "$1" -ec '
        command -v gcc >/dev/null
        command -v colcon >/dev/null
        test -f /opt/ros/humble/lib/libmppi_controller.so
        test -f /opt/ros/humble/lib/libnav2_smac_planner.so
        if [[ $1 == roscar-webots:humble ]]; then
            test -f /opt/ros/humble/lib/librmw_cyclonedds_cpp.so
            test -f /tmp/mid360/install/setup.bash
            test -x /tmp/mid360/install/point_lio/lib/point_lio/pointlio_mapping
            test -x /tmp/mid360/install/small_gicp_relocalization/lib/small_gicp_relocalization/small_gicp_relocalization_node
        fi
    ' bash "$1"
}

status=0
if [[ -x "$WEBOTS_HOME/MacOS/webots" && -f "$WEBOTS_HOME/Resources/version.txt" ]] &&
    [[ $(<"$WEBOTS_HOME/Resources/version.txt") == R2025a ]]; then
    echo "Webots R2025a  $WEBOTS_HOME"
else
    echo "请安装 Webots R2025a 或指定 WEBOTS_APP。检查路径为 $WEBOTS_HOME" >&2
    status=1
fi
if ! docker info >/dev/null 2>&1; then
    echo '请安装 Docker CLI，启动本地 Docker 并检查 DOCKER_HOST 或 DOCKER_CONTEXT。' >&2
    exit 1
fi
if [[ -x .venv/bin/python ]] && ! .venv/bin/python -IB -c 'import sys; sys.exit(sys.version_info < (3, 10))'; then
    echo '已有 .venv 不兼容，请在新目录用 Python 3.12 准备仿真。' >&2
    exit 1
fi
if ! check_python; then
    if [[ $mode == --prepare ]]; then
        prepare_python
        check_python
    else
        echo '缺少 .venv 或 Python 依赖，请运行 scripts/prepare_sim_env.sh --prepare。' >&2
        status=1
    fi
fi

images=(roscar-navigation-test)
if "$all"; then images+=(roscar-webots:humble); fi
for image in "${images[@]}"; do
    if ! image_exists "$image"; then
        if [[ $mode != --prepare ]]; then
            echo "缺少镜像 ${image}，请加 --prepare 准备。" >&2
            status=1
            continue
        fi
        df -h .
        if [[ $image == roscar-navigation-test ]]; then
            # Neither Dockerfile needs the host checkout or private deploy files as context.
            if ! image_exists roscar-humble-test; then
                docker build -t roscar-humble-test - < deploy/humble-test.Dockerfile
            fi
            docker build -t roscar-navigation-test - < deploy/navigation-test.Dockerfile
        else
            bash scripts/webots/prepare.sh
        fi
    fi
    if ! check_image "$image"; then
        echo "镜像 $image 未通过依赖检查，请核对 Docker 和镜像版本。" >&2
        exit 1
    fi
    echo "已检查 $image"
done
exit "$status"
