from setuptools import find_packages, setup

package_name = 'arise_handeye'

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
    maintainer='arise',
    maintainer_email='leop94@live.com',
    description=('Eye-in-hand calibration (Tsai-Lenz) of a camera on a robot arm, '
                 'from end-effector and ArUco marker poses'),
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            f'hand_eye_calibration_node = {package_name}.hand_eye_calibration_node:main',
        ],
    },
)