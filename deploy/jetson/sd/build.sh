#!/bin/bash
# Build a private Orin Nano SD image in a fresh directory. No device access.
set -euo pipefail
cd "$(dirname "$0")/../../.."
recipe=$PWD/deploy/jetson/sd
mkdir -p build
work=$(mktemp -d "$PWD/build/jetson-sd.XXXXXXXX")
echo "Working in $work"
py=${VISION_PYTHON:-python3}
"$py" deploy/jetson/package.py --output "$work"
mv "$work/1086-fuel-jetson.tar.gz" "$work/kit.tgz"
mkdir "$work/empty" "$work/wheels"
docker build --platform linux/arm64 -t cv1086-sd-builder:local -f deploy/orangepi/Builder.Dockerfile "$work/empty"
cd "$work"
fetch() {
    curl -qfsSL --proto '=https' --proto-redir '=https' --retry 3 "$1" -o "$2"
}
fetch 'https://developer.nvidia.com/downloads/embedded/L4T/r36_Release_v4.4/jp62-r1-orin-nano-sd-card-image.zip' jp.zip
echo '3cfaa8346b96aa82529cdb72faf4550cbb43ecee1efc6f1b616d52dfe199916d  jp.zip' | shasum -a 256 -c -
"$py" -m zipfile -e jp.zip .
fetch 'https://files.pythonhosted.org/packages/b9/d2/06ec5cd9ad9835ebd7e8f28b2a4c808215fca39e180dc4f95f26b98a45e7/pupil_apriltags-1.0.4.post11.tar.gz' pupil.tar.gz
fetch 'https://ports.ubuntu.com/ubuntu-ports/pool/main/libj/libjpeg-turbo/libjpeg-turbo8-dev_2.1.2-0ubuntu1_arm64.deb' jpeg.deb
fetch 'https://ports.ubuntu.com/ubuntu-ports/pool/universe/v/v4l-utils/v4l-utils_1.22.1-2build1_arm64.deb' v4l.deb
pip_args=(download --only-binary=:all: --no-deps -d wheels --implementation cp --python-version 3.10 --abi cp310)
python3 -m pip "${pip_args[@]}" --platform manylinux2014_aarch64 \
    numpy==1.26.4 opencv-contrib-python-headless==4.10.0.84 PyYAML==6.0.2 pybind11==2.13.6
python3 -m pip "${pip_args[@]}" --platform linux_aarch64 \
    --index-url https://wpilib.jfrog.io/artifactory/api/pypi/wpilib-python-release-2024/simple/ \
    pyntcore==2024.3.2.1 robotpy-wpinet==2024.3.2.1 robotpy-wpiutil==2024.3.2.1
shasum -a 256 -c "$recipe/inputs.sha256"
docker run --rm --platform linux/arm64 --network none -v "$work:/work" -v "$recipe:/recipe:ro" \
    -w /work cv1086-sd-builder:local bash -euc '
mkdir -p /check/rootfs
dd if=sd-blob.img of=/tmp/base.ext4 bs=1M skip=1493 count=21468 status=none
debugfs -R "rdump / /check/rootfs" /tmp/base.ext4
rm /tmp/base.ext4
bash /recipe/compile.sh
bash /recipe/prepare.sh
bash /recipe/assemble.sh'
echo "Private image in $work"
