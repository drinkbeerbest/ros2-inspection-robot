from glob import glob
from setuptools import setup

package_name = 'inspection_scheduler'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*.json') + glob('models/*.npz')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Chen Jiaxin, Fan Yongxin',
    maintainer_email='student@example.com',
    description='Inspection task scheduling and learning based evaluation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'scheduler_node = inspection_scheduler.scheduler_node:main',
            'scenario_manager = inspection_scheduler.scenario_manager:main',
            'collect_dataset = inspection_scheduler.collect_dataset:main',
            'train_model = inspection_scheduler.train_model:main',
            'plot_results = inspection_scheduler.plot_results:main',
        ],
    },
)
