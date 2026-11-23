from setuptools import find_packages, setup

package_name = 'ros2run_hmi_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='changmin',
    maintainer_email='changminc@gmail.com',
    description='Unity와 로봇 시스템 사이의 중계 노드 (골격)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hmi_bridge_node = ros2run_hmi_bridge.hmi_bridge_node:main',
            'test_cli = ros2run_hmi_bridge.hmi_cli:main',
        ],
    },
)
