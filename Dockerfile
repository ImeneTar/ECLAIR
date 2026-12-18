# ECLAIR (IROS 2024, "Interactive Reinforcement Learning from Natural Language Feedback")
# Headless, CPU-only replication image.
#
#   docker build --progress=plain -t osrr/imenetar__eclair:demo .
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=97 \
#       --name osrr_eclair osrr/imenetar__eclair:demo
#
# The default command (docker/run_demo.sh) builds the two ROS 2 packages with colcon,
# unit-checks the advice-shaping update rule and re-analyses the bundled user-study
# logs (Results/) exactly as Plots.ipynb does, printing "[demo] RESULT: PASS|FAIL".
# Figures go to $ECLAIR_OUTPUT_DIR (default: a new temporary directory); mount a host
# folder and set the variable to keep them, e.g. -v "$PWD/out:/out" -e ECLAIR_OUTPUT_DIR=/out
# The live experiment needs an Anki Vector robot (anki_vector SDK), an OpenAI API key
# (gpt-3.5-turbo / Whisper) and a human participant, so it is not part of the demo.
FROM ros:foxy-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive PYTHONDONTWRITEBYTECODE=1 MAKEFLAGS=-j3
# The image's ROS apt source (snapshots.ros.org/foxy/final) now answers 403; colcon and
# rclpy are already installed, so drop that source and take pip from Ubuntu only.
RUN rm -f /etc/apt/sources.list.d/ros2-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends python3-pip \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir \
        "numpy==1.24.4" "scipy==1.10.1" "matplotlib==3.7.5" "seaborn==0.13.2" \
        "pandas==2.0.3" "openpyxl==3.1.5"

COPY . /eclair
RUN useradd -m eclair && chmod +x /eclair/docker/run_demo.sh
USER eclair
WORKDIR /home/eclair
CMD ["/eclair/docker/run_demo.sh"]
