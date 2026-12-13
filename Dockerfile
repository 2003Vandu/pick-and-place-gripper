# ROS 2 Lyrical Luth (ROS_DISTRO=lyrical, Ubuntu 26.04) - smallest official image that has rclpy/tf2/msgs
FROM ros:lyrical-ros-base
RUN apt-get update \
 && apt-get install -y --no-install-recommends mosquitto python3-numpy python3-paho-mqtt ros-lyrical-tf2-ros-py \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY iodd iodd
COPY config config
COPY web web
COPY ur5e_pick_place ur5e_pick_place
COPY tests tests
COPY entrypoint.sh .
RUN chmod +x entrypoint.sh
EXPOSE 8080 9001
ENTRYPOINT ["/app/entrypoint.sh"]
