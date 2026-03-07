from setuptools import setup

package_name = 'tf_work'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, package_name + '.task1', package_name + '.task2', package_name + '.task3', package_name + '.task4'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/task1_static_tf.launch.py', 'launch/task2_dynamic_tf.launch.py', 'launch/task3_tf_listener.launch.py', 'launch/task4_dynamic_manager.launch.py']),
        ('share/' + package_name + '/srv', ['srv/TFQuery.srv']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='liuyuxin',
    maintainer_email='liuyuxin070805@163.com',
    description='TF coordinate transformation work for ROS2 assessment',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'static_tf_broadcaster = tf_work.task1.static_tf_broadcaster:main',
            'dynamic_tf_broadcaster = tf_work.task2.dynamic_tf_broadcaster:main',
            'tf_listener_node = tf_work.task3.tf_listener_node:main',
            'dynamic_tf_manager = tf_work.task4.dynamic_tf_manager:main',
        ],
    },
)
