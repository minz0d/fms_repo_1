ARG AMO_ROS_IMAGE=osrf/ros:jazzy-desktop-full
FROM ${AMO_ROS_IMAGE}

WORKDIR /app
ENV PYTHONUNBUFFERED=1 ROS_LOG_DIR=/tmp/ros
COPY common/ common/
COPY server/ server/
USER 10001:10001
CMD ["python3", "-m", "server.interface"]
