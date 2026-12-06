from setuptools import find_packages, setup

package_name = 'chair_hw'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ryota',
    maintainer_email='ryota.ema9646@gmail.com',
    description='実機（Pico）とつなぐ hw_bridge',
    license='TBD',
    entry_points={
        'console_scripts': [
            'hw_bridge = chair_hw.hw_bridge:main',
        ],
    },
)
