from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'robot_slam'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join("share/", package_name, "launch"), glob("launch/*")),
        (os.path.join("share/", package_name, "config"), glob("config/*")),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.pgm')),
        (os.path.join('share', package_name, 'maps', 'robot_map'), glob('maps/robot_map/*')),
        
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sundar',
    maintainer_email='sundaramn353@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
