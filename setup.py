from glob import glob

from setuptools import find_packages, setup

package_name = 'hand_eye_calibration_ros2'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arise',
    maintainer_email='leop94@live.com',
    description='Eye-in-hand camera calibration from an ArUco marker, manual or automatic.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            f'hand_eye_calibration_node = {package_name}.calibration_node:main',
            f'auto_calibrator = {package_name}.auto_calibrator:main',
        ],
    },
)
