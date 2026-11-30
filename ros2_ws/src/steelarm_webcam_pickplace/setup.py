from glob import glob
from setuptools import find_packages, setup

package_name = 'steelarm_webcam_pickplace'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'webcam_pickplace = steelarm_webcam_pickplace.webcam_pickplace:main',
        'pickplace_arm_adapter = steelarm_webcam_pickplace.pickplace_arm_adapter:main',
    ]},
)
