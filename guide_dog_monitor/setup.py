from setuptools import find_packages, setup

package_name = 'guide_dog_monitor'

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
    maintainer='janith',
    maintainer_email='janithchamikara13@gmail.com',
    description='System monitor for the Jetson and the Go2, logged to CSV for each run',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'system_monitor = guide_dog_monitor.system_monitor:main'
        ],
    },
)
