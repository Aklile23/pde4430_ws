from setuptools import find_packages, setup

package_name = 'bayrobot_tasks'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aklile Mengiste',
    maintainer_email='akliletilahun@gmail.com',
    description='Python task nodes for BayRobot (PDE4430 coursework)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'object_detector = bayrobot_tasks.object_detector:main',
            'push_mission = bayrobot_tasks.push_mission:main',
        ],
    },
)
