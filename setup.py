from setuptools import find_packages, setup

package_name = 'sartek_otopilot_gorev'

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
    maintainer='talha',
    maintainer_email='266978523+talhaF2F@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'otopilot_gorev = sartek_otopilot_gorev.otopilot_gorev:main',
            'test_yki = sartek_otopilot_gorev.test_yki:main',
        ],
    },
)
