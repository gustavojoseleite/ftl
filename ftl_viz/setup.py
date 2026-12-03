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
        'Visualização do comboio no RViz, ao vivo e pelo bag, e o vídeo do comboio montado '
        'depois, a partir do bag, com o erro lateral ao longo da rota.'),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'convoy_viz = ftl_viz.node:main',
            'layout_video = ftl_viz.layout_video:main',
            'layout_live = ftl_viz.layout_live:main',
            'layout_rviz = ftl_viz.layout_rviz:main',
        ],
    },
)
