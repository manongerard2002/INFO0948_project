from setuptools import find_packages, setup

package_name = 'pizza_client_locations'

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
    maintainer_email='Manon.Gerard@student.uliege.be',
    description='Publishes the locations of pizza clients',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pizza_client_locations_publisher = pizza_client_locations.pizza_client_locations_publisher:main'
        ],
    },
)
