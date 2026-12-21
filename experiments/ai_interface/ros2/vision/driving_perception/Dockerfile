FROM amode-lane-v4:jazzy-cpu

WORKDIR /app
ENV ROS_LOG_DIR=/tmp/ros ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
COPY common/ common/
COPY vision/driving_perception/server.py server.py
USER 10001:10001
CMD ["python3", "server.py"]
