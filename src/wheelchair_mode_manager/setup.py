from setuptools import setup

package_name = 'wheelchair_mode_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='thehashtagboy',
    maintainer_email='thehashtagboy@example.com',
    description='Mode manager for wheelchair mapping and localization bringups',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mode_manager_node = wheelchair_mode_manager.mode_manager_node:main',
        ],
    },
)
