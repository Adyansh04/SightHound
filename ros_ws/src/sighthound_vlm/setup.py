from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'sighthound_vlm'

setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/config', glob('config/*.yaml')),
        (f'share/{PACKAGE}/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Adyansh',
    maintainer_email='gupta.adyansh@gmail.com',
    description='A vision-language model on the ladders whose stance geometry left unknown.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={'console_scripts': [f'stance_checker = {PACKAGE}.stance_checker:main']},
)
