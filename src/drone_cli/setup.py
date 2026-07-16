from setuptools import setup

package_name = 'drone_cli'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name, ['package.xml']),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@jetson.local',
    description='CLI tool for PX4 drone control',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'drone = drone_cli.main:main',
        ],
    },
)
