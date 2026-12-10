from glob import glob

from setuptools import find_packages, setup

package_name = 'uas_onboarding'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gavin Chen',
    maintainer_email='gavin@example.com',
    description='UTAT UAS onboarding project: autonomous PX4 offboard control',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission = uas_onboarding.mission_node:main',
        ],
    },
)
