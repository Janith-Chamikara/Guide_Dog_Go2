from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'guide_dog_perception_extended'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # ros2 run guide_dog_perception_extended build_trt_engines.sh
        (os.path.join('lib', package_name), ['scripts/build_trt_engines.sh']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='oxy',
    maintainer_email='janithc@wso2.com',
    description='Face recognition and enrollment for the guide dog (publishes /detected_face)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'face_recognition_node = guide_dog_perception_extended.face_recognition_node:main',
            'enroll_faces = guide_dog_perception_extended.enroll_faces:main',
        ],
    },
)
