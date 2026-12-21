from setuptools import find_packages, setup

package_name = 'object_perception'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dot-ruth',
    maintainer_email='ruthgetaneh5@gmail.com',
    description='Colour-based object detection with depth',
    license='MIT',
    entry_points={
        'console_scripts': [
            'color_detector = object_perception.color_detector:main',
        ],
    },
)
