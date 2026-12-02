FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-venv \
    ros-jazzy-geometry-msgs ros-jazzy-sensor-msgs \
    && rm -r /var/lib/apt/lists/*

COPY src/requirements.txt /tmp/teleop-requirements.txt
RUN python3 -m venv --system-site-packages /opt/teleop-ci \
    && /opt/teleop-ci/bin/python -m pip install pytest -r /tmp/teleop-requirements.txt

ENV PATH="/opt/teleop-ci/bin:${PATH}" CI_PYTHON=/opt/teleop-ci/bin/python
