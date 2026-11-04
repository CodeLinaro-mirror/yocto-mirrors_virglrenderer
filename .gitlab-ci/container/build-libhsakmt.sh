#!/bin/bash

set -e
set -o pipefail
set -o xtrace

HSAKMT_ROCM_SYSTEMS_SHA="${HSAKMT_ROCM_SYSTEMS_SHA:?set HSAKMT_ROCM_SYSTEMS_SHA}"
HSAKMT_PREFIX="${HSAKMT_PREFIX:-/usr/local}"
HSAKMT_WORK_DIR=$(mktemp -d)
trap 'rm -rf "$HSAKMT_WORK_DIR"' EXIT

git init -q "$HSAKMT_WORK_DIR/source"
git -C "$HSAKMT_WORK_DIR/source" remote add origin https://github.com/ROCm/rocm-systems.git
git -C "$HSAKMT_WORK_DIR/source" fetch --filter=blob:none --depth=1 origin "$HSAKMT_ROCM_SYSTEMS_SHA"
git -C "$HSAKMT_WORK_DIR/source" sparse-checkout init --cone
git -C "$HSAKMT_WORK_DIR/source" sparse-checkout set projects/rocr-runtime/libhsakmt
git -C "$HSAKMT_WORK_DIR/source" checkout --detach FETCH_HEAD
[[ $(git -C "$HSAKMT_WORK_DIR/source" rev-parse HEAD) == "$HSAKMT_ROCM_SYSTEMS_SHA" ]]

cmake -S "$HSAKMT_WORK_DIR/source/projects/rocr-runtime/libhsakmt" \
      -B "$HSAKMT_WORK_DIR/build" -G Ninja \
      -DCMAKE_BUILD_TYPE=RelWithDebInfo \
      -DCMAKE_INSTALL_PREFIX="$HSAKMT_PREFIX" -DCMAKE_INSTALL_LIBDIR=lib \
      -DBUILD_SHARED_LIBS=ON -DHSAKMT_WERROR=OFF
cmake --build "$HSAKMT_WORK_DIR/build" --target hsakmt --parallel "${FDO_CI_CONCURRENT:-4}"
cmake --install "$HSAKMT_WORK_DIR/build"
