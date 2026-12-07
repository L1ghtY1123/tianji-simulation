# Kit and its complete Python environment are provided by the workstation, read-only.
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3.12 libpython3.12 libvulkan1 libgl1 libegl1 libglu1-mesa libglib2.0-0t64 \
    libx11-6 libsm6 libxrender1 libxext6 libxfixes3 libxcursor1 libxi6 libxrandr2 \
    libxinerama1 libxkbcommon-x11-0 libxt6t64 libxcb-xinerama0 libxcb-cursor0 \
    libasound2t64 libnss3 libgomp1 libatomic1 libfontconfig1 libfreetype6 ca-certificates \
    && rm -rf /var/lib/apt/lists/*
