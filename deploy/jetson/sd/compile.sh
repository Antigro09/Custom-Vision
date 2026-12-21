#!/bin/bash
# Compile in a disposable readback of the actual JetPack filesystem.
set -euo pipefail
cd /work
sha256sum -c /recipe/inputs.sha256
root=/check/rootfs
test -f "$root/etc/nv_tegra_release"
app=/opt/vision
dst=$root$app
# Only this build directory in the scratch filesystem is replaced.
rm -rf "$dst"
mkdir -p "$dst"/{python,bin}
tar -xzf kit.tgz --strip-components=1 -C "$dst"
(cd "$dst"; sha256sum -c --quiet SHA256SUMS)
python - <<'PY'
import zipfile
for entry in open("/recipe/inputs.sha256"):
    name = entry.split()[1]
    if name.endswith(".whl"):
        zipfile.ZipFile(name).extractall("/check/rootfs/opt/vision/python")
PY
dpkg-deb -x jpeg.deb "$root"
dpkg-deb -x v4l.deb /tmp/videos
cp /tmp/videos/usr/bin/v4l2-ctl "$dst/bin/"
cp "$root/usr/share/doc/libv4l-0/copyright" "$dst/v4l-utils.copyright"
cp pupil.tar.gz "$root/tmp/"
tar -xf pupil.tar.gz --strip-components=2 -C "$dst/python" --wildcards '*/src/pupil_apriltags/*.py'
cd "$root"
# No device nodes are mounted into the build.
mkdir -p proc/self
ln -sfn /usr/bin/cmake proc/self/exe
chroot . /bin/bash -euc '
cd /opt/vision
export PATH=$PWD/bin:$PATH JETSON_PYTHON=/usr/bin/python3 PYTHONPATH=$PWD/python:$PWD
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
mkdir -p python/pupil_apriltags-1.0.4.post11.dist-info
printf "Metadata-Version: 2.1\nName: pupil-apriltags\nVersion: 1.0.4.post11\n" >python/pupil_apriltags-1.0.4.post11.dist-info/METADATA
python3 -c "import cv2,numpy,yaml,ntcore,pupil_apriltags,tensorrt;print(cv2.__version__,numpy.__version__,tensorrt.__version__,pupil_apriltags.__version__)"
v4l2-ctl --version
bash scripts/build_fuel_decode.sh
bash scripts/build_mjpeg_decode.sh
mkdir -p build
/usr/local/cuda/bin/nvcc -std=c++17 -arch=sm_87 -O3 --shared --cudart shared -Xcompiler=-fPIC native/cuda_preprocess.cu -o build/cuda_preprocess.so
sha256sum native/cuda_preprocess.cu scripts/build_cuda_preprocess.sh >build/cuda_preprocess.sources
sed "s/-mcpu=native/-mtune=cortex-a78/" scripts/build_pupil.sh >scripts/arm-pupil.sh
PUPIL_SOURCE_ARCHIVE=/tmp/pupil.tar.gz bash scripts/arm-pupil.sh
rm scripts/arm-pupil.sh
python3 -c "from custom_vision import _mjpeg_decode,_fuel_decode; import ctypes; ctypes.CDLL(\"build/cuda_preprocess.so\")"
'
