from setuptools import find_packages, setup

package_name = 'signal_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jinse12',
    maintainer_email='you@example.com',
    description='UNO Q 신호등 노드: 신호 결정, /traffic_light 발행, Bridge로 MCU LED 제어',
    license='MIT',
    entry_points={
        'console_scripts': [
            'signal_node = signal_pkg.signal_node:main',
        ],
    },
)
