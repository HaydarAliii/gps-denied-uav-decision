#!/bin/bash
# Installs the ONNX Runtime C++ library without sudo (29.12.2026).
# Same version as the Python package that checks the model (~/gp_ml, onnxruntime 1.32.0).
# The prebuilt package is unpacked under ~/gp_packages/onnxruntime. CMake finds it through ONNXRUNTIME_ROOT.
set -e
VERSION=1.32.0
TARGET=~/gp_packages/onnxruntime
NAME=onnxruntime-linux-x64-$VERSION
URL=https://github.com/microsoft/onnxruntime/releases/download/v$VERSION/$NAME.tgz
mkdir -p ~/gp_packages/downloads
cd ~/gp_packages/downloads
[ -f $NAME.tgz ] || curl -fL --retry 3 -o $NAME.tgz $URL
echo "size: $(stat -c %s $NAME.tgz) bytes"
rm -rf $TARGET && mkdir -p $TARGET
tar -xzf $NAME.tgz -C $TARGET --strip-components=1
ls $TARGET $TARGET/lib $TARGET/include | head -30
echo INSTALL_DONE
