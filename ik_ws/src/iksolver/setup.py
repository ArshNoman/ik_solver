from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'iksolver'

setup(
    name=package_name,
    version='0.1.5',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='arshnoman',
    maintainer_email='arshnoman2270@gmail.com',
    description='Minimal inverse kinematics software layer for a LeArm 6DOF arm.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'solver = iksolver.solver:main',
            'link = iksolver.link:main',
            'input = iksolver.input:main',
        ],
    },
)
