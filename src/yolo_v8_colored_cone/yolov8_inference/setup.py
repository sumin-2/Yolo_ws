from setuptools import setup

package_name = 'yolov8_inference'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your@email.com',
    description='YOLOv8 inference node for ROS2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yolo_node = yolov8_inference.yolo_node:main',
            'erp_cone_node = yolov8_inference.erp_cone:main',
            'cone_path = yolov8_inference.cone_path:main'
        ],
    },
)

