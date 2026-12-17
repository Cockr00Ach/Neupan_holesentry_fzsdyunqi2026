from glob import glob
from setuptools import find_packages, setup

package_name = 'fzsd_sentry_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='baymaxwish',
    maintainer_email='baymaxwish@localhost.localdomain',
    description='MID360 and Point-LIO frame and navigation input adapters',
    license='MIT',
    entry_points={'console_scripts': [
        'sensor_adapter = fzsd_sentry_hardware.sensor_adapter:main',
        'sensor_stream_warmup = fzsd_sentry_hardware.stream_warmup:main',
    ]},
)
