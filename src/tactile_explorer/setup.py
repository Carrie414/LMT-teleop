from glob import glob

from setuptools import setup

package = 'tactile_explorer'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    package_data={package: ['materials/*.json']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/config', glob('config/*.yaml')),
        ('share/' + package + '/launch', glob('launch/*.py')),
        ('share/' + package + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},   # 没有它 colcon test 会改用 unittest，一条测试都不运行
    zip_safe=False,
    maintainer='LMT team',
    maintainer_email='todo@tum.de',
    description='触觉探索：路径推荐、软硬判断、视觉定位、数字孪生显示和实验记录',
    license='MIT',
    entry_points={'console_scripts': [
        'explorer = tactile_explorer.explorer_node:main',
        'board_vision = tactile_explorer.vision_node:main',
        'calibration = tactile_explorer.calibration_node:main',
        'calibration_page = tactile_explorer.calib_page:main',
        'board_record = tactile_explorer.board_record:main',
        'dashboard = tactile_explorer.dashboard:main',
        'rviz_board = tactile_explorer.rviz_board:main',
        'auto_operator = tactile_explorer.auto_operator:main',
        'keyboard_operator = tactile_explorer.keyboard_operator:main',
        'offline_sim = tactile_explorer.offline_sim:main',
        'experiment = tactile_explorer.experiment:main',
        'check_run = tactile_explorer.check_run:main',
        'check_collect = tactile_explorer.check_collect:main',
        'gazebo_collect = tactile_explorer.gazebo_collect:main',
        'gazebo_board = tactile_explorer.gazebo_board:main',
    ]},
)
