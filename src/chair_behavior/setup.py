from setuptools import find_packages, setup

package_name = 'chair_behavior'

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
    maintainer='ryotaema',
    maintainer_email='147678932+ryotaema@users.noreply.github.com',
    description='上位FSM＋BTによる逃げる椅子の振る舞い制御',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'behavior_node = chair_behavior.behavior_node:main',
        ],
    },
)
