from setuptools import find_packages, setup

package_name = 'hand_eye_cali'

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
    maintainer='rxx',
    maintainer_email='837850248@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'eye_in_hand_cali = hand_eye_cali.eye_in_hand:main',
            'test = hand_eye_cali.test:main'
        ],
    },
)
