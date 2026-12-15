from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'pipe_tracker'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Abyasa Pradhipta',
    maintainer_email='abyasa@example.com',
    description='Pipe detection (HSV) and lateral offset for the underwater pipeline simulation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pipe_detector = pipe_tracker.pipe_detector:main',
            'pipe_follow = pipe_tracker.pipe_follow:main',
            'save_image = pipe_tracker.save_image:main',
        ],
    },
)
