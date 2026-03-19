import os
from setuptools import setup
from glob import glob

setup(
    name='kidnapped_robot',
    version='0.0.1',
    packages=['kidnapped_robot'],
    install_requires=['setuptools'],
    data_files=[
        ('share/kidnapped_robot/launch', glob('launch/*.py')),
    ],
    entry_points={
        'console_scripts': [
            'failure_detector = kidnapped_robot.failure_detector:main',
            'recovery_node = kidnapped_robot.recovery_node:main',
            'test_scenarios = kidnapped_robot.test_scenarios:main',
            'motion_test = kidnapped_robot.motion_test:main',
            'multi_recovery = kidnapped_robot.multi_recovery:main',
            'multi_test = kidnapped_robot.multi_test:main',
            'noise_test = kidnapped_robot.noise_test:main',
        ],
    },
)
