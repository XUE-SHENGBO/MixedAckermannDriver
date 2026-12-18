from setuptools import find_packages, setup

package_name = 'driver_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/driver.launch.py']),
        ('share/' + package_name, ['../config.env']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lfzyzl',
    maintainer_email='e1513085@u.nus.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'car_sim = driver_pkg.AckermannSim:main',
            'main_ctl = driver_pkg.MainController:main',
            'keyboard_teleop = driver_pkg.keyboard_teleop:main',
        ],
    },
)
