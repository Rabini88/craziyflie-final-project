#!/usr/bin/env bash
# Build the official Crazyflie firmware Python bindings ("cffirmware") with the
# two small additions this sim needs (extPos update + read access to the EKF's
# internal state/covariance). Result goes in ./build/ next to this script.
#
# Needs: git, a C compiler (Xcode command line tools on a Mac), python3,
#        and swig  (Mac: `brew install swig`, or `pip install swig`).
#
# Usage:  ./build_cffirmware.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
FW_COMMIT="d794c5c"            # the commit our EKF notes were verified against
FW_DIR="$HERE/build/crazyflie-firmware"
PY="${PYTHON:-python3}"

mkdir -p "$HERE/build"
if [ ! -d "$FW_DIR" ]; then
  git clone https://github.com/bitcraze/crazyflie-firmware.git "$FW_DIR"
fi
cd "$FW_DIR"
git fetch --depth 1 origin "$FW_COMMIT" 2>/dev/null || true
git checkout -q "$FW_COMMIT" 2>/dev/null || echo "note: could not pin $FW_COMMIT, using current checkout"
git submodule update --init --depth 1 vendor/CMSIS

# our additions (idempotent)
if ! grep -q "mm_position.h" bindings/cffirmware.i; then
  git apply "$HERE/cffirmware_bindings.patch"
fi

# generate build/include/generated/autoconf.h for the Crazyflie 2.1 Brushless
make cf21bl_defconfig
make -C build prepare

"$PY" -m pip install -q setuptools numpy matplotlib
make bindings_python PYTHON="$PY"

cp build/cffirmware.py build/_cffirmware*.so "$HERE/build/"
echo
echo "Built. Try it from the repo root with:  $PY -m estimation.examples.se3_helix_on_estimate"
