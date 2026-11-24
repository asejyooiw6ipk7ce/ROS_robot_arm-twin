from setuptools import find_packages, setup

package_name = 'ros2run_task_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/task.yaml',
            'config/mock_control.yaml',
            'config/mock_scene.yaml',
            'config/real_scene_feed.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='changmin',
    maintainer_email='changminc@gmail.com',
    description='미션 순서(찾기, 집기, 놓기, 확인)를 실행하는 노드 (골격)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'task_node = ros2run_task_manager.task_node:main',
            'mock_control_node = ros2run_task_manager.mock_control_node:main',
            'mock_perception_node = ros2run_task_manager.mock_perception_node:main',
        ],
    },
)
