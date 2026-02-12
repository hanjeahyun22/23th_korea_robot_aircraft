from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'gz'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/worlds', glob('worlds/*.sdf')),
        # models 폴더 안의 모든 파일과 서브폴더 안의 파일들만 복사
        *[(f'share/{package_name}/models/alti_transition_quad/' + os.path.relpath(path, 'models/alti_transition_quad'), [path]) 
            for path in glob('models/alti_transition_quad/**/*', recursive=True) if os.path.isfile(path)],
        *[(f'share/{package_name}/models/skywalker_x8_quad/' + os.path.relpath(path, 'models/skywalker_x8_quad'), [path]) 
            for path in glob('models/skywalker_x8_quad/**/*', recursive=True) if os.path.isfile(path)],
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pnuav',
    maintainer_email='pnuav@todo.todo',
    description='Gazebo models and launch files for PNUAV simulation.',
    license='Apache-2.0',
   # tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)

