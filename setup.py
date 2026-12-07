import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'tb3_predictive_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ayan',
    maintainer_email='Mushok1@users.noreply.github.com',
    description='Predictive dynamic obstacle avoidance vs. reactive MPPI on TurtleBot3 Burger (ROS 2 Humble).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Nodes will be registered here as we build Weeks 3-6:
            # 'moving_obstacles = tb3_predictive_nav.moving_obstacles:main',
            # 'obstacle_detector = tb3_predictive_nav.obstacle_detector:main',
            # 'obstacle_tracker = tb3_predictive_nav.obstacle_tracker:main',
            # 'obstacle_predictor = tb3_predictive_nav.obstacle_predictor:main',
            # 'run_experiments = tb3_predictive_nav.run_experiments:main',
        ],
    },
)
