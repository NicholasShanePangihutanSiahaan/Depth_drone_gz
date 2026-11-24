#!/usr/bin/env bash
# Builds a pinned backend outside the project; no sudo or system library changes.
set -eo pipefail
BIEVR_WORKSPACE=${BIEVR_WORKSPACE:-"$HOME/mid360_bievr_backend"}
BIEVR_BUILD_JOBS=${BIEVR_BUILD_JOBS:-2}
BIEVR_REF=2306022e341e98ce84244f92ba7d26f047b41dbc
CERES_REF=85331393dc0dff09f6fb9903ab0c4bfa3e134b01
case "$BIEVR_BUILD_JOBS" in ''|*[!0-9]*|0) echo 'BIEVR_BUILD_JOBS must be positive' >&2; exit 1;; esac
for bin in git cmake colcon python3; do command -v "$bin" >/dev/null; done
# Source the verified Livox overlay in the calling shell before running this.
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="$BIEVR_BUILD_JOBS"
export MAKEFLAGS="-j$BIEVR_BUILD_JOBS"
mkdir -p "$BIEVR_WORKSPACE/src" "$BIEVR_WORKSPACE/deps"
export CCACHE_DIR="$BIEVR_WORKSPACE/deps/ccache"
export CCACHE_TEMPDIR="$BIEVR_WORKSPACE/deps/ccache-tmp"
mkdir -p "$CCACHE_DIR" "$CCACHE_TEMPDIR"
fetch_pinned() {
  local destination=$1 url=$2 revision=$3
  if [[ ! -e "$destination" ]]; then
    git init "$destination"
    git -C "$destination" remote add origin "$url"
    git -C "$destination" fetch --depth 1 origin "$revision"
    git -C "$destination" checkout --detach FETCH_HEAD
  fi
  [[ "$(git -C "$destination" rev-parse HEAD)" == "$revision" ]] || {
    echo "Refusing existing checkout at another commit: $destination" >&2; exit 1;
  }
  [[ -z "$(git -C "$destination" status --porcelain)" ]] || {
    echo "Refusing modified dependency checkout: $destination" >&2; exit 1;
  }
}
fetch_pinned "$BIEVR_WORKSPACE/deps/ceres" https://github.com/ceres-solver/ceres-solver.git "$CERES_REF"
fetch_pinned "$BIEVR_WORKSPACE/src/BIEVR-LIO" https://github.com/ethz-asl/BIEVR-LIO.git "$BIEVR_REF"
cmake -S "$BIEVR_WORKSPACE/deps/ceres" -B "$BIEVR_WORKSPACE/deps/ceres-build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$BIEVR_WORKSPACE/deps/install" \
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF \
  -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  -DMINIGLOG=ON -DGFLAGS=OFF -DSUITESPARSE=OFF \
  -DLAPACK=OFF -DEIGENMETIS=OFF -DSCHUR_SPECIALIZATIONS=OFF
cmake --build "$BIEVR_WORKSPACE/deps/ceres-build" --parallel "$BIEVR_BUILD_JOBS"
cmake --install "$BIEVR_WORKSPACE/deps/ceres-build"
export CMAKE_PREFIX_PATH="$BIEVR_WORKSPACE/deps/install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
cd "$BIEVR_WORKSPACE"
colcon build --base-paths src/BIEVR-LIO --packages-up-to bievr_lio_ros2 \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DCeres_DIR="$BIEVR_WORKSPACE/deps/install/lib/cmake/Ceres" \
  -DCMAKE_DISABLE_FIND_PACKAGE_glog=ON \
  --parallel-workers 1
python3 - "$BIEVR_WORKSPACE" "$BIEVR_REF" "$CERES_REF" <<'PY'
import json,sys
from pathlib import Path
root=Path(sys.argv[1]); share=root/'install/bievr_lio_ros2/share/bievr_lio_ros2'
(share/'mid360_source_manifest.json').write_text(json.dumps(dict(
    upstream_commit=sys.argv[2],ceres_commit=sys.argv[3],prefix=str(root),
    ceres_build='isolated_static_pic_miniglog_eigen_sparse_no_cuda'),indent=2)+'\n')
PY
printf 'Backend built. Source: %s/install/setup.bash\n' "$BIEVR_WORKSPACE"
