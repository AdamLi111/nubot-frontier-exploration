from setuptools import find_packages, setup

package_name = 'nubot_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/manual_explore.launch.xml', 'launch/explore.launch.xml']),
        ('share/' + package_name + '/config',
            ['config/nubot_nav.rviz', 'config/nav2_params.yaml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AdamLi111',
    maintainer_email='lhc2032520067@gmail.com',
    description='Map the nubot simulation with Nav2 and SLAM, manually or with frontier '
                'exploration',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'explore = nubot_nav.explore:main',
        ],
    },
)
