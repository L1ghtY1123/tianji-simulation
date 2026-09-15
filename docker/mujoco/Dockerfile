FROM python:3.12-slim-bookworm

ARG MUJOCO_VERSION=3.10.0
ARG NUMPY_VERSION=2.5.1

LABEL org.opencontainers.image.title="Tianji Marvin MuJoCo digital twin" \
      org.opencontainers.image.description="Isolated Marvin M6 controller-compatible MuJoCo twin" \
      tianji.component="mujoco-twin"

# MuJoCo itself is a wheel.  The small runtime package set below enables its
# GLFW viewer over a mounted host X11 socket; headless physics uses the same
# image and never opens a display.
RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        libegl1 \
        libgl1 \
        libglfw3 \
        libx11-6 \
        libxcursor1 \
        libxext6 \
        libxi6 \
        libxinerama1 \
        libxrandr2 \
    && rm -rf /var/lib/apt/lists/* \
    && python -m pip install --no-cache-dir \
        "mujoco==${MUJOCO_VERSION}" \
        "numpy==${NUMPY_VERSION}"

ARG TIANJI_MUJOCO_VERSION=dev
LABEL org.opencontainers.image.version="${TIANJI_MUJOCO_VERSION}"

WORKDIR /opt/tianji-simulation
COPY marvin ./marvin
COPY scripts/run_digital_twin.py ./scripts/run_digital_twin.py
COPY assets/marvin_urdf ./assets/marvin_urdf
COPY --from=tianji_base extensions/models/marvin-model/resources/Marvin_M6_RAG100P_description /opt/tianji-base/extensions/models/marvin-model/resources/Marvin_M6_RAG100P_description
COPY --from=tianji_base extensions/models/pickplace-scene/scene_runtime /opt/tianji-base/extensions/models/pickplace-scene/scene_runtime

ENV PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONPATH=/opt/tianji-base/extensions/models/pickplace-scene \
    TIANJI_BASE_ROOT=/opt/tianji-base

# Controller commands arrive on 4729/udp.  State packets are sent back to the
# SDK client's 4730/udp; no host port publishing is used by the launcher,
# because both peers live on the isolated bridge.
EXPOSE 4729/udp
STOPSIGNAL SIGINT

ENTRYPOINT ["python", "scripts/run_digital_twin.py", "--backend", "mujoco", "--no-camera-server"]
CMD ["--scene", "pickplace"]
