from setuptools import find_packages, setup

package_name = 'map_explo'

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
    maintainer='group10',
    maintainer_email='groupe10@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_discover = map_explo.map_explo:main',
            'delivery = map_explo.delivery:main',
            'follow_path = map_explo.follow_path:main',
            'goal_provider = map_explo.goal_provider:main'
        ],
    },
)
