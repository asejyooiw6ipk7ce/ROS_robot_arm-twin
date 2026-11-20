from setuptools import find_packages, setup

package_name = 'ros2run_mock'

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
    maintainer='TODO',
    maintainer_email='TODO@TODO',
    description='실기 없이 전체 흐름을 돌리는 가짜 perception, control 노드 (골격)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mock_perception_node = ros2run_mock.mock_perception_node:main',
            'mock_control_node = ros2run_mock.mock_control_node:main',
        ],
    },
)
