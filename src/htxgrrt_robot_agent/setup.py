from setuptools import find_packages, setup

package_name = 'htxgrrt_robot_agent'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='piuslim373',
    maintainer_email='piuslim373@gmail.com',
    description='The robot side of the htxgrrt C2 link, and the mission executor',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_agent = htxgrrt_robot_agent.robot_agent:main',
            'mission_executor = htxgrrt_robot_agent.mission_executor:main',
        ],
    },
)
