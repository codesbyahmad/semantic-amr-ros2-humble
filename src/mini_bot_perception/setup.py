from setuptools import find_packages, setup

package_name = 'mini_bot_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ahetsam Umer',
    maintainer_email='70177744@student.uol.edu.pk',
    description=(
        'YOLOv8-based semantic mapper with mock fallback for mini_bot '
        '(namespace /bot_1).'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'semantic_mapper = mini_bot_perception.semantic_mapper:main',
        ],
    },
)
