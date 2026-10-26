from setuptools import find_packages, setup

package_name = 'capture_service'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='유하민',
    maintainer_email='yhm2409@gmail.com',
    description='/capture_image (std_srvs/Trigger) 요청을 받으면 최신 카메라 이미지를 PNG로 저장하는 서비스',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'capture_image_server = capture_service.capture_image_server:main',
        ],
    },
)
