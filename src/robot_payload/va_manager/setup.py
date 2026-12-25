from setuptools import find_packages, setup

package_name = 'va_manager'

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
    description='Video analytics for missions: on/off, asks the VA over HTTP, publishes anomalies',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'va_manager_node = va_manager.va_manager_node:main',
        ],
    },
)
