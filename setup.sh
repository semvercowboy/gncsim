#!/bin/bash
export CC=${CC:-gcc}
export CXX=${CXX:-g++}
export BUILD_ROOT=$(pwd)
export INSTALL_PREFIX=${INSTALL_PREFIX:-/usr/local}
export LD_LIBRARY_PATH=${BUILD_ROOT}/build/lib:${LD_LIBRARY_PATH:-}
