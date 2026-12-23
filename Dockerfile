# ORORA (ICRA 2023) - headless, CPU-only demo image (ROS 1 Noetic).
#
# Build:
#   docker build -t orora:demo .
# Run on the public MulRan "ParkingLot" sample (181 MB, no form or account; about 10 min):
#   docker run --rm orora:demo
# Keep the download and the results (the directory must be writable by uid 1000):
#   docker run --rm -v <data>:/data orora:demo
# Your own MulRan sequence (global_pose.csv + polar_oxford_form/), read-only:
#   docker run --rm -v <MulRan>/KAIST03:/seq:ro -e DATASET=mulran -e SEQ_DIR=/seq orora:demo
# Boreas 2021-01-19-15-08 (1.3 GB, public S3 bucket; not one of the paper's datasets):
#   docker run --rm -v <data>:/data -e DATASET=boreas orora:demo
# Options: ALGORITHMS, EXTRACTORS, CHECK_STOP_MOTION, TANGENTIAL_DEG, BORDER_FIX (see docker/run_demo.sh).

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403: use packages.ros.org and the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        unzip patch libtbb-dev python3-numpy python3-opencv python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/orora
RUN chmod +x /catkin_ws/src/orora/docker/*.sh /catkin_ws/src/orora/docker/*.py \
    && . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

# Second workspace with docker/keypoint_border_fix.patch, used only with -e BORDER_FIX=true
# (docker/eval_lateral_sign.patch is only a proposal and is not applied anywhere in this image)
RUN . /opt/ros/noetic/setup.sh && mkdir -p /catkin_ws_fix/src \
    && cp -r /catkin_ws/src/orora /catkin_ws_fix/src/orora \
    && cd /catkin_ws_fix/src/orora && patch -p1 < docker/keypoint_border_fix.patch \
    && cd /catkin_ws_fix && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

RUN useradd -m -u 1000 orora && mkdir -p /data && chown orora:orora /data
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1 MPLBACKEND=Agg DATA_DIR=/data
USER orora
WORKDIR /home/orora
CMD ["/catkin_ws/src/orora/docker/run_demo.sh"]
