#!/usr/bin/env bash
# Build the Docker image, build twin_vo with colcon inside it, and launch the KITTI stereo VO.
# The container itself is described in docker/docker-compose.yml; this script adds the checks and
# the X11 setup around it.
#
# Usage (on the host, from anywhere):
#   ./run.sh                          # sequence 00 with the Features and Trajectory windows
#   ./run.sh sequence:=05 fps:=5.0    # any kitti_stereo_vo.launch.py argument
#   ./run.sh rviz:=true               # also the 3D view in RViz
#   ./run.sh display:=false           # headless
#   ./run.sh --yes                    # download KITTI without asking, if it is missing
#
# Needs Docker with the compose plugin. If the KITTI odometry data is not in doc/data/KITTI,
# the script offers to download it (23 GB, grayscale images + ground-truth poses).
# The estimated trajectory is written to results/stereo_<sequence>.txt.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"

KITTI=doc/data/KITTI
KITTI_URL=https://s3.eu-central-1.amazonaws.com/avg-kitti

assume_yes=false
launch_args=()
for arg in "$@"; do
    if [ "$arg" = "--yes" ] || [ "$arg" = "-y" ]; then assume_yes=true; else launch_args+=("$arg"); fi
done

# Download <name>.zip from KITTI and extract it into $KITTI/<name>/ (resumes a partial download)
download_kitti() {
    local name=$1 zip="$KITTI/$1.zip"
    echo "==> Downloading $name.zip"
    if command -v wget >/dev/null; then
        wget --continue --show-progress -q -O "$zip" "$KITTI_URL/$name.zip"
    else
        curl -fL --continue-at - -o "$zip" "$KITTI_URL/$name.zip"
    fi
    echo "==> Extracting $name.zip"
    rm -rf "${KITTI:?}/$name.partial"
    if command -v unzip >/dev/null; then
        unzip -q "$zip" -d "$KITTI/$name.partial"
    else
        python3 -m zipfile -e "$zip" "$KITTI/$name.partial"
    fi
    mv "$KITTI/$name.partial" "$KITTI/$name"
    rm "$zip"
}

if [ ! -d "$KITTI/data_odometry_gray" ] || [ ! -d "$KITTI/data_odometry_poses" ]; then
    echo "KITTI odometry data not found in $PWD/$KITTI."
    echo "It can be downloaded from $KITTI_URL: 23 GB, plus as much again while extracting."
    echo "The KITTI license allows non-commercial use only: https://www.cvlibs.net/datasets/kitti/"
    if ! $assume_yes; then
        if [ ! -t 0 ]; then echo "Run ./run.sh --yes to download it." >&2; exit 1; fi
        read -r -p "Download it now? [y/N] " answer
        [[ "$answer" =~ ^[Yy] ]] || { echo "No data, stopping." >&2; exit 1; }
    fi
    mkdir -p "$KITTI"
    [ -d "$KITTI/data_odometry_poses" ] || download_kitti data_odometry_poses
    [ -d "$KITTI/data_odometry_gray" ] || download_kitti data_odometry_gray
fi
mkdir -p results

if [ -n "${DISPLAY:-}" ]; then
    # Let the container's root user open windows on this display
    if command -v xhost >/dev/null; then xhost +local:root >/dev/null; fi
else
    echo "==> No DISPLAY: running without windows"
    launch_args+=(display:=false)
fi

echo "==> Building the Docker image"
docker compose -f docker/docker-compose.yml build

echo "==> Building twin_vo and launching the stereo VO (Ctrl+C to stop)"
exec docker compose -f docker/docker-compose.yml run --rm vo ${launch_args[@]+"${launch_args[@]}"}
