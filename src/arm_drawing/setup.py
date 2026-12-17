from setuptools import setup

package_name = 'arm_drawing'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='BT5 Robotic Arm Team',
    maintainer_email='maintainer@example.com',
    description='Normalized letter stroke generator for dry-run drawing.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'draw_text_preview = arm_drawing.preview:main',
        ],
    },
)
