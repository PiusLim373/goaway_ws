from setuptools import find_packages, setup

package_name = 'goaway_sim'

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
    maintainer='piuslim373',
    maintainer_email='piuslim373@gmail.com',
    description='Sim2Sim stand-ins for the mock robot: Unitree motion switcher mock, auto stand',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'mock_switcher = goaway_sim.mock_switcher:main',
            'auto_stand = goaway_sim.auto_stand:main',
            'fake_camera = goaway_sim.fake_camera:main',
        ],
    },
)
