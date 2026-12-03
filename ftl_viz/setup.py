from glob import glob

from setuptools import setup

package_name = 'ftl_viz'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gustavo',
    maintainer_email='gujoseleite@gmail.com',
    description=(
        'Layout do comboio no RViz, ao vivo e pelo bag: vista de cima, desvio de cada trator '
        'em relação ao caminho da pickup ao longo da rota e tabela.'),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'layout_rviz = ftl_viz.layout_rviz:main',
        ],
    },
)
