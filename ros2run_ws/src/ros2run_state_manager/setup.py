from setuptools import find_packages, setup

package_name = 'ros2run_state_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/state.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='changmin',
    maintainer_email='changminc@gmail.com',
    description='시스템 상태 전이와 명령 가드를 관리하는 노드',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'state_node = ros2run_state_manager.state_node:main',
        ],
    },
)
