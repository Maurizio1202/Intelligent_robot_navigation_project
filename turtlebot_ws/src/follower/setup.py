from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'irn_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='thatsrux',
    maintainer_email='thatsrux@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'target_detector = irn_project.target_detector:main',
        'target_follower = irn_project.target_follower:main',
        'autonomous_hunter = irn_project.autonomous_hunter:main',
        ],
    },
)
