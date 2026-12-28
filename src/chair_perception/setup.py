from glob import glob

from setuptools import find_packages, setup

package_name = 'chair_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ryotaema',
    maintainer_email='147678932+ryotaema@users.noreply.github.com',
    description='カメラ画像から人の関節を推定し，距離・姿勢・座る兆候を判定する',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = chair_perception.perception_node:main',
            'camera_node = chair_perception.camera_node:main',
            'perception_replay = chair_perception.replay:main',
            'synthetic_perception = chair_perception.synthetic_node:main',
            'v4l2_controls = chair_perception.v4l2_controls:main',
        ],
    },
)
