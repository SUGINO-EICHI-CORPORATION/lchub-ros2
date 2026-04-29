from setuptools import find_packages, setup

package_name = 'lchub_ros_py'

install_requires = [
    'setuptools',
    'pyserial',
]

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(include=[package_name, f'{package_name}.*']),
    install_requires=install_requires,
    zip_safe=True,
    maintainer='kageki.matsunaka',
    maintainer_email='matsunaka@sugino-h.com',
    description='Python helpers for the lchub_ros ROS 2 bridge package.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
)
