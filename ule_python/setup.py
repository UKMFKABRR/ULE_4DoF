from glob import glob

from setuptools import setup

package_name = 'ule_python'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ilmu',
    maintainer_email='ilmu@todo.todo',
    description='ROS 2 control nodes for the 4-DoF upper limb exoskeleton',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joint_commander = ule_python.joint_commander:main',
            'gui = ule_python.gui:main',
            'sine_test = ule_python.sine_test:main',
            'pose_teleop = ule_python.pose_teleop:main',
        ],
    },
)
