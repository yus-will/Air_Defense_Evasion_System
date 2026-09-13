from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'hss_kacinma'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yusuf',
    maintainer_email='yusufcansahin359@gmail.com',
    description='HSS (Hava Savunma Sistemi) tehdit bolgesi kacinma katmani',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            # Cekirdek kacinma dugumu -- takip_ws/ucak_takip_ws'in yaninda calisir.
            'hss_kacinma_node = hss_kacinma.hss_kacinma_node:main',
            # UI/GCS gelistiricisi icin durum koprusu.
            'hss_ui_koprusu = hss_kacinma.hss_ui_koprusu:main',
            # HSS bolgelerini elle JSON duzenlemeden yonetmek icin sade arayuz.
            'hss_bolge_duzenleyici = hss_kacinma.hss_bolge_duzenleyici:main',
            # Gercek harita uzerinde tiklayarak bolge ekleme + canli ucak konumu.
            'hss_harita = hss_kacinma.hss_harita_sunucusu:main',
        ],
    },
)
