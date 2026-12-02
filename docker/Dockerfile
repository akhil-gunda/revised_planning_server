# syntax=docker/dockerfile:1
# Build context: the repository root (see compose.yaml).

ARG BASE_IMAGE=ghcr.io/tesseract-robotics/tesseract_ros2:jazzy-0.35

# Upstream Tesseract image plus the dependencies shared by the planning server
# packages: the typed planning interfaces and the patched tesseract_rosutils.
FROM ${BASE_IMAGE} AS tesseract_ros2

ARG ROS_DISTRO=jazzy
ARG CURRENT_UID=1000:1000

USER root

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        git \
        openssh-client \
        python3-colcon-common-extensions \
        python3-vcstool \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-xacro \
    && rm -rf /var/lib/apt/lists/*

RUN user_id="${CURRENT_UID%%:*}" \
    && group_id="${CURRENT_UID##*:}" \
    && existing_user="$(getent passwd "${user_id}" | cut -d: -f1)" \
    && existing_group="$(getent group "${group_id}" | cut -d: -f1)" \
    && if [ -z "${existing_group}" ]; then \
         groupadd --gid "${group_id}" tesseract; \
         existing_group=tesseract; \
       fi \
    && if [ -n "${existing_user}" ]; then \
         usermod --login tesseract \
                 --home /home/tesseract \
                 --gid "${group_id}" \
                 "${existing_user}"; \
       else \
         useradd --uid "${user_id}" \
                 --gid "${group_id}" \
                 --home-dir /home/tesseract \
                 --shell /bin/bash \
                 tesseract; \
       fi \
    && install -d -o "${user_id}" -g "${group_id}" /home/tesseract

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

COPY docker/dependencies.repos /opt/planning_dependencies/dependencies.repos

RUN \
    mkdir -p -m 700 /root/.ssh \
    && cd /opt/planning_dependencies \
    && mkdir -p src \
    && GIT_TERMINAL_PROMPT=0 \
       vcs import --shallow --input dependencies.repos src \
    && source /opt/tesseract_ros2/install/setup.bash \
    && colcon build \
        --packages-select \
          tesseract_rosutils \
          tesseract_planning_profile_msgs \
          tesseract_planning_instruction_msgs \
          tesseract_planning_interfaces \
        --allow-overriding tesseract_rosutils \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log src

USER tesseract


# Revised planning server, trajectory conversion service and kinematics service.
# Robot descriptions are not part of the image; they come from a descriptions
# image mounted at runtime (see compose.yaml and entrypoint.sh).
FROM tesseract_ros2 AS tesseract_ros2_moveit_simple_planning_server

USER root

COPY tesseract_planning_conversions /opt/revised_planning_server/src/tesseract_planning_conversions
COPY revised_planning_server /opt/revised_planning_server/src/revised_planning_server
COPY tesseract_planning_kinematics_msgs /opt/revised_planning_server/src/tesseract_planning_kinematics_msgs
COPY tesseract_planning_kinematics /opt/revised_planning_server/src/tesseract_planning_kinematics

RUN cd /opt/revised_planning_server \
    && source /opt/planning_dependencies/install/setup.bash \
    && colcon build \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log src

COPY --chmod=755 docker/entrypoint.sh /usr/local/bin/entrypoint.sh

USER tesseract
WORKDIR /home/tesseract
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
