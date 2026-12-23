from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'mini_bot_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ahmad Sheraz',
    maintainer_email='70177829@student.uol.edu.pk',
    description=(
        'SLAM Toolbox online-async config and frontier explorer for mini_bot '
        '(namespace /bot_1).'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'frontier_explorer = mini_bot_slam.frontier_explorer:main',
        ],
    },
)
