from setuptools import find_packages, setup
import glob
import os

package_name = 'autonomous_bot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/worlds', glob.glob('worlds/*')),
        ('share/' + package_name + '/launch', glob.glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'numpy==1.26'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'behavior_controller = autonomous_bot.behavior_controller:main',
            'obstacle_avoider = autonomous_bot.obstacle_avoider:main',
            
        ],
    },
)
