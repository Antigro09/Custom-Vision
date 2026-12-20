FROM cv1086-sd-builder:local
ENV CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 RPYBUILD_PARALLEL=2
RUN apt-get update && apt-get install -y --no-install-recommends build-essential cmake ninja-build pkg-config libopencv-dev libjpeg62-turbo-dev libv4l-dev curl git \
    && rm -rf /var/lib/apt/lists/*
RUN python -m pip install --no-cache-dir 'setuptools>=68,<80' wheel packaging 'setuptools-scm>=8,<9' scikit-build 'cmake<4' \
    'pybind11==2.13.6' 'numpy==1.26.4' 'PyYAML==6.0.2' 'opencv-contrib-python-headless==4.10.0.84'
RUN python -m pip install --no-cache-dir --no-build-isolation 'pupil-apriltags==1.0.4.post11'
RUN python -m pip install --no-cache-dir 'pyntcore==2026.2.1.1'
RUN apt-get update && apt-get install -y --no-install-recommends v4l-utils && rm -rf /var/lib/apt/lists/*
RUN python -m pip install --no-cache-dir 'pytest>=8,<9' 'jsonschema>=4,<5'
RUN curl --fail --retry 3 --location --proto '=https' https://codeload.github.com/AprilRobotics/apriltag/tar.gz/94be783968e5091bcc9972c72c84fd63efce2935 -o /tmp/tag.tar.gz \
    && echo '9cd32cbdafab30e34609eb141376d4288cfea6c3c0b3a24eb01e0d8ae5291226  /tmp/tag.tar.gz' | sha256sum -c - \
    && mkdir /apriltag && tar xzf /tmp/tag.tar.gz --strip-components=1 -C /apriltag
