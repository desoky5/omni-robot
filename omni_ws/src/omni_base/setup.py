from glob import glob

from setuptools import setup

package_name = 'omni_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Omar Desoky',
    maintainer_email='todo@todo.com',
    description='Twist in, wheel speeds to the STM32 over serial, odometry out',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': ['base_bridge = omni_base.base_bridge:main'],
    },
)
