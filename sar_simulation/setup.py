from setuptools import setup
import os
from glob import glob

package_name = 'sar_simulation'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        # Drone model files
        (os.path.join('share', package_name, 'models/sar_drone'), glob('models/sar_drone/*.sdf')),
        (os.path.join('share', package_name, 'models/sar_drone'), glob('models/sar_drone/*.config')),
        (os.path.join('share', package_name, 'models/sar_drone/meshes'), glob('models/sar_drone/meshes/*')),
        (os.path.join('share', package_name, 'models/sar_drone/materials/textures'), glob('models/sar_drone/materials/textures/*')),
        (os.path.join('share', package_name, 'models/sar_drone/materials/scripts'), glob('models/sar_drone/materials/scripts/*')),
        # Pine Tree model files
        (os.path.join('share', package_name, 'models/Pine_Tree'), glob('models/Pine_Tree/*.sdf')),
        (os.path.join('share', package_name, 'models/Pine_Tree'), glob('models/Pine_Tree/*.config')),
        (os.path.join('share', package_name, 'models/Pine_Tree/meshes'), glob('models/Pine_Tree/meshes/*')),
        (os.path.join('share', package_name, 'models/Pine_Tree/materials/textures'), glob('models/Pine_Tree/materials/textures/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Inigo Chandia',
    maintainer_email='inigorri@live.com',
    description='Gazebo worlds for SAR Swarm',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'circle_flight = sar_bringup.circle_flight:main',
        ],
    },
)
