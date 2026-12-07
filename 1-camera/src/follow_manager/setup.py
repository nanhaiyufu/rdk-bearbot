from setuptools import setup

package_name = 'follow_manager'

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
    description='人体跟随状态机与 /cmd_vel 策略节点',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'follow_manager = follow_manager.follow_manager_node:main',
        ],
    },
)
