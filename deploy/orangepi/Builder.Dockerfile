# ARM64 Debian matching the pinned Armbian userspace. No attached block devices.
FROM python:3.12-slim@sha256:2c941e860699f878900b0edc2403613c234d4b32eda3cc9fa7036991a2a63c4a
ENV DEBIAN_FRONTEND=noninteractive PYTHONDONTWRITEBYTECODE=1 PIP_DISABLE_PIP_VERSION_CHECK=1
RUN sed -i 's|http://deb.debian.org|https://deb.debian.org|g' /etc/apt/sources.list.d/debian.sources && apt-get update \
    && apt-get install -y --no-install-recommends e2fsprogs fdisk gdisk xz-utils gnupg zstd rsync openssh-client ca-certificates \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /work
