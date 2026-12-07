from setuptools import setup

package_name = 'voice_alert'

setup(
    name=package_name,
    version='0.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sunrise',
    maintainer_email='sunrise@example.com',
    description='本地 espeak-ng TTS 语音告警节点',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'voice_alert = voice_alert.voice_alert_node:main',
        ],
    },
)
