from setuptools import setup

package_name = 'self_echo_filter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sentry',
    maintainer_email='lthzs@qq.com',
    description='Filter the robot\'s own lidar echoes out of the navigation scan',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'self_echo_filter = self_echo_filter.self_echo_filter_node:main',
        ],
    },
)
