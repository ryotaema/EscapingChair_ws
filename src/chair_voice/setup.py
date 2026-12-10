from setuptools import find_packages, setup

package_name = 'chair_voice'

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
    description='椅子がしゃべる voice_node（Ollama で画像からセリフを作り，VOICEVOX で鳴らす）',
    license='TBD',
    entry_points={
        'console_scripts': [
            'voice_node = chair_voice.voice_node:main',
            'voice_sheet = chair_voice.sheet:main',
        ],
    },
)
