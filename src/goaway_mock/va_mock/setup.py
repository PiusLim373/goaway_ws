from setuptools import find_packages, setup

package_name = 'va_mock'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['static/*']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='piuslim373',
    maintainer_email='piuslim373@gmail.com',
    description='A stand-in for the video analytics container: buttons instead of detection',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'va_mock_node = va_mock.va_mock_node:main',
        ],
    },
)
