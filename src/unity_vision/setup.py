"""Install the package scaffold and its package-share assets."""

from pathlib import Path

from setuptools import find_packages, setup

package_name = 'unity_vision'
data_files = [
    ('share/ament_index/resource_index/packages',
     ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml', 'README.md']),
]
# Preserve nested asset paths; never install bytecode or hidden placeholders.
for asset_dir in ["config", "launch", "models"]:
    for path in sorted(Path(asset_dir).rglob('*')):
        if (path.is_file()
                and not any(part.startswith('.') or part == '__pycache__'
                            for part in path.parts)
                and path.suffix not in ('.pyc', '.pyo')):
            data_files.append(
                ('share/' + package_name + '/' + str(path.parent),
                 [str(path)]))

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team Unity',
    maintainer_email='team-unity@example.invalid',
    description='Perception package scaffold.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'unity_object_detector = unity_vision.object_detector:main',
        'unity_detection_localizer = unity_vision.detection_localizer:main',
        'unity_3d_mapper = unity_vision.mapper_3d:main',
        'unity_detection_confirmer = unity_vision.detection_confirmer:main',
    ]},
)
