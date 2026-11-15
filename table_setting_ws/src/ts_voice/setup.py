from setuptools import find_packages, setup

package_name = 'ts_voice'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='송우주',
    maintainer_email='a29194661@gmail.com',
    description='BT /ts/say 음성 안내',
    license='Apache-2.0',
    entry_points={'console_scripts': ['say_node = ts_voice.say_node:main']},
)
