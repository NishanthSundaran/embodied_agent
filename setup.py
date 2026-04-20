from setuptools import find_packages, setup
from glob import glob

package_name = 'nishanth_embodied_agent'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=[
        'setuptools',
        'anthropic',
        # cv_bridge on ROS 2 Humble is built against numpy 1.x; numpy 2
        # triggers "_ARRAY_API not found" and then a SIGSEGV in the
        # agent. opencv-python 4.11+ pulls numpy>=2, so pin it too.
        'numpy<2',
        'opencv-python<4.11',
    ],
    zip_safe=True,
    maintainer='Nishanth Sundaran',
    maintainer_email='sundharnishanth@gmail.com',
    description='Embodied LLM agent for UR3e in Gazebo + MoveIt 2.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'agent_node = nishanth_embodied_agent.agent_node:main',
            'agent_cli   = nishanth_embodied_agent.agent_cli:main',
        ],
    },
)
