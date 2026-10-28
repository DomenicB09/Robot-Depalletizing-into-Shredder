from glob import glob
from setuptools import setup

package_name = 'piper_depal'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team Thema 3',
    maintainer_email='team@example.com',
    description='Depalettierung mit AgileX PiPER (MoveIt 2)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ziel1_pick_place = piper_depal.ziel1_pick_place:main',
        ],
    },
)
