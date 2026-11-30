from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'sighthound_dataset'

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
    description="The first hours on the robot: bags, snapshots on the remote's buttons, "
    'and reports.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            f'snapshot = {PACKAGE}.snapshot:main',
            f'remote_actions = {PACKAGE}.remote_actions:main',
            f'bag_report = {PACKAGE}.bag_report:main',
            f'sim_remote = {PACKAGE}.sim_remote:main',
            f'step_test = {PACKAGE}.step_test:main',
            f'ladder_cloud = {PACKAGE}.ladder_cloud:main',
        ]
    },
)
