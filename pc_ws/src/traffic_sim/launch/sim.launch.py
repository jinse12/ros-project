"""PC 실행 파일: fig8_sim(시뮬레이터) + 차량 노드

    ros2 launch traffic_sim sim.launch.py              # 차량 4대
    ros2 launch traffic_sim sim.launch.py num_cars:=1  # 차량 1대
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

START_INDEX = [50, 150, 250, 350]   # 차량별 출발 위치 (경로 400점 중 인덱스, 교차점 100·300은 피함)


def make_nodes(context):
    num_cars = int(LaunchConfiguration('num_cars').perform(context))
    starts = START_INDEX[:num_cars]

    sim = Node(package='traffic_sim', executable='fig8_sim', output='screen',
               parameters=[{'num_cars': num_cars, 'start_index': starts}])
    # 차량마다 같은 vehicle_node를 이름·출발 위치만 바꿔 실행
    vehicles = [
        Node(package='traffic_sim', executable='vehicle_node',
             name=f'vehicle_car{i + 1}', output='screen',
             parameters=[{'car_name': f'car{i + 1}', 'start_index': s}])
        for i, s in enumerate(starts)
    ]
    return [sim] + vehicles


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_cars', default_value='4'),
        OpaqueFunction(function=make_nodes),
    ])
