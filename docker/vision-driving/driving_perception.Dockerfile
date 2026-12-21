FROM amode-lane-v4:jazzy-cpu

WORKDIR /app
ENV ROS_LOG_DIR=/tmp/ros ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
COPY udp/common/ common/
COPY Vision/driving_perception/server.py Vision/driving_perception/stopline.py ./
USER 10001:10001
CMD ["python3", "server.py"]
