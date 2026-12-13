from setuptools import find_packages, setup

package_name = 'inspection_simulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lucky',
    maintainer_email='67011698@kmitl.ac.th',
    description='Manual control and wall-constrained kinematics',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'surface_sim = inspection_simulation.surface_sim:main',
            'keyboard = inspection_simulation.keyboard:main',
            'inspector = inspection_simulation.inspector:main',
        ],
    },
)
