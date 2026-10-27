from glob import glob

from setuptools import find_packages, setup

package_name = 'ts_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='권혁신',
    maintainer_email='gurtls20924@gmail.com',
    description='Gazebo 시뮬: LIMO 크기 받침대 + OMX-F 팔',
    license='Apache-2.0',
    entry_points={'console_scripts': ['drive = ts_sim.drive:main']},
)
