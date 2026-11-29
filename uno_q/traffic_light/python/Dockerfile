# UNO Q의 OS는 Debian 13이라 ROS 2 Jazzy를 apt로 바로 설치할 수 없다.
# 그래서 ROS 2 공식 이미지(arm64)를 컨테이너로 실행한다.
FROM docker.io/ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y python3-pip && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r /app/requirements.txt --break-system-packages

WORKDIR /ros2_ws
COPY ./src /ros2_ws/src
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build"

CMD ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash && ros2 run signal_pkg signal_node"]
