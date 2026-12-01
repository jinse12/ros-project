"""PC 실행 파일: fig8_sim(시뮬레이터) + 차량 노드

    ros2 launch traffic_sim sim.launch.py              # 차량 4대
    ros2 launch traffic_sim sim.launch.py num_cars:=1  # 차량 1대
    ros2 launch traffic_sim sim.launch.py same_speed:=true     # 모든 차량 같은 속도
    ros2 launch traffic_sim sim.launch.py show_window:=false   # 화면 없이 실행 (테스트용)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SPEED_SCALE = [1.0, 1.3, 0.8, 1.1]   # 차량별 속도 배율 (빠른 차가 느린 차에 다가가면 멈추는 것을 보이기 위함)
START_INDEX = [50, 150, 250, 350]   # 차량별 출발 위치 (경로 400점 중 인덱스, 교차점 100·300은 피함)


def make_nodes(context):
    num_cars = int(LaunchConfiguration('num_cars').perform(context))
    stop_offset = int(LaunchConfiguration('stop_offset').perform(context))
    same_speed = LaunchConfiguration('same_speed').perform(context).lower() in ('true', '1')
    show_window = LaunchConfiguration('show_window').perform(context).lower() in ('true', '1')
    starts = START_INDEX[:num_cars]

    sim = Node(package='traffic_sim', executable='fig8_sim', output='screen',
               parameters=[{'num_cars': num_cars, 'start_index': starts,
                            'stop_offset': stop_offset, 'show_window': show_window}])
    # 차량마다 같은 vehicle_node를 이름·출발 위치만 바꿔 실행
    # (stop_offset 은 fig8_sim이 그리는 정지선과 같은 값을 써야 한다)
    vehicles = [
        Node(package='traffic_sim', executable='vehicle_node',
             name=f'vehicle_car{i + 1}', output='screen',
             parameters=[{'car_name': f'car{i + 1}', 'start_index': s,
                          'num_cars': num_cars, 'stop_offset': stop_offset,
                          'speed_scale': 1.0 if same_speed else SPEED_SCALE[i]}])
        for i, s in enumerate(starts)
    ]
    return [sim] + vehicles


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_cars', default_value='4'),
        DeclareLaunchArgument('stop_offset', default_value='18'),
        DeclareLaunchArgument('show_window', default_value='true'),
        DeclareLaunchArgument('same_speed', default_value='false'),
        OpaqueFunction(function=make_nodes),
    ])
