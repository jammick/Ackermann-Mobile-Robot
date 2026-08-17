from setuptools import setup

package_name = 'r3plus_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ackermann',
    maintainer_email='dev@r3plus.com',
    description='Ackermann Node Manager',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'r3plus_manager_node = r3plus_manager.r3plus_manager_node:main',
        ],
    },
)
