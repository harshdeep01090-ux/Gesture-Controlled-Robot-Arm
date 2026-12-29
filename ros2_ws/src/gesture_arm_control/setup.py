from setuptools import setup

name = 'gesture_arm_control'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{name}']),
        (f'share/{name}', ['package.xml']),
        (f'share/{name}/launch', ['launch/arm.launch.py']),
        (f'share/{name}/config', ['config/arm.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Turns simple commands into arm and gripper motion, with simulated motors.',
    license='MIT',
    entry_points={'console_scripts': [
        f'sim_driver = {name}.sim_driver:main',
        f'arm_commander = {name}.arm_commander:main',
        f'gesture_bridge = {name}.gesture_bridge:main',
        f'send = {name}.send:main',
        f'check_arm = {name}.check_arm:main',
    ]},
)
