from setuptools import setup

package_name = 'ule_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ilmu',
    maintainer_email='ilmu@todo.todo',
    description='Range-of-motion exercise GUI for the ULE',
    license='TODO',
    entry_points={
        'console_scripts': [
            'rom_gui = ule_control.rom_gui:main',
            'rehab_monitor = ule_control.rehab_monitor:main',
        ],
    },
)
