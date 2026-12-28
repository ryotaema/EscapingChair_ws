from glob import glob

from setuptools import find_packages, setup

package_name = 'chair_fake'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/scenarios', glob('scenarios/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ryotaema',
    maintainer_email='147678932+ryotaema@users.noreply.github.com',
    description='ハード・カメラなしで動かすための疑似認識とモックハードウェア',
    license='MIT',
    entry_points={
        'console_scripts': [
            'fake_perception = chair_fake.fake_perception:main',
            'mock_hardware = chair_fake.mock_hardware:main',
            'sim_person = chair_fake.sim_person:main',
            'sim_monitor = chair_fake.sim_monitor:main',
        ],
    },
)
