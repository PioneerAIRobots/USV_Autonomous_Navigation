from setuptools import setup

package_name = 'usv_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='khan',
    maintainer_email='khan@todo.todo',
    description='Goal following and LiDAR obstacle avoidance for a USV',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'navigator = usv_navigation.navigator:main',
            'send_goal = usv_navigation.send_goal:main',
        ],
    },
)
