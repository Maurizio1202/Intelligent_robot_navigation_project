from setuptools import find_packages, setup

package_name = 'behavioral_trees_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='angelo',
    maintainer_email='angelo@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'main_tree = behavioral_trees_pkg.main_tree:main',
            'aruco_tf_bridge = behavioral_trees_pkg.vision.aruco_tf_bridge:main',
            'costmap_printer = behavioral_trees_pkg.vision.costmap_printer:main',
        ],
    },
)
