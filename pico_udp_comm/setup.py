from setuptools import setup

package_name = 'pico_udp_comm'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mithril',
    maintainer_email='18ksl@queensu.ca',
    description='UDP communication node for Raspberry Pi Pico',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pico_udp_node = pico_udp_comm.pico_udp_node:main',
        ],
    },
)
