#!/usr/bin/bash
# UNO Q에서 실행: 스케치 업로드 → ROS 2 컨테이너 빌드 → signal_node 실행
#   사용법:  ROS_DOMAIN_ID=37 ./run.sh      (PC와 같은 번호)
set -e
cd "$(dirname "$0")"
DOMAIN_ID="${ROS_DOMAIN_ID:-37}"

# 1) MCU 스케치 업로드 + router 시작 (App 이름은 ~/ArduinoApps/traffic_light 기준)
arduino-app-cli app start user:traffic_light

# 2) ROS 2 이미지 빌드 (처음 한 번은 오래 걸림)
docker build -t traffic_light_ros python/.

# 3) signal_node 실행
#    --net=host                : PC와 같은 네트워크로 토픽 통신
#    -v ...arduino-router.sock : 컨테이너 안에서 Bridge(MCU) 사용
docker rm -f traffic_light_ros >/dev/null 2>&1 || true
docker run -it --net=host --name traffic_light_ros \
  -e ROS_DOMAIN_ID="$DOMAIN_ID" \
  -v /var/run/arduino-router.sock:/var/run/arduino-router.sock \
  traffic_light_ros
