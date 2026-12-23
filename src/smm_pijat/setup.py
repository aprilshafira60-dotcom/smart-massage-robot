from glob import glob

from setuptools import find_packages, setup

package_name = 'smm_pijat'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
        ('share/' + package_name + '/config/templates', glob('config/templates/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shafira',
    maintainer_email='aprilshafira60-dotcom@users.noreply.github.com',
    description='Smart Massage Machine: scan, template pijat, lengan AR4 + gantry XY.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'scanner = smm_pijat.nodes.scanner_node:main',
            'massage = smm_pijat.nodes.massage_node:main',
            'sim_gantry = smm_pijat.nodes.sim_gantry_node:main',
            'sim_sensors = smm_pijat.nodes.sim_sensors_node:main',
            'gui = smm_pijat.gui.main_window:main',
            'plan_cli = smm_pijat.core.templates.cli:main',
            'gantry_check = smm_pijat.hardware.gantry_check:main',
        ],
    },
)
