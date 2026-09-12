"""hss_kacinma + hss_ui_koprusu dugumlerini birlikte baslatir.

takip_ws / ucak_takip_ws'in launch dosyalarina DOKUNMAZ -- bu, mevcut
takip sistemine EK olarak ayri bir terminalde/launch'ta calistirilir
(bkz. Desktop/TAKIP_SISTEMI_BASLATMA.txt akisindaki gibi ayri bir adim)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    varsayilan_bolgeler = os.path.join(
        get_package_share_directory('hss_kacinma'), 'config', 'hss_bolgeleri.json')

    bolgeler_dosyasi_arg = DeclareLaunchArgument(
        'bolgeler_dosyasi', default_value=varsayilan_bolgeler,
        description='HSS bolge tanimlarinin oldugu JSON dosyasi')
    own_navsat_topic_arg = DeclareLaunchArgument(
        'own_navsat_topic', default_value='uav1/mavros/global_position/global',
        description='Kendi ucagimizin konum topic i')
    hedef_navsat_topic_arg = DeclareLaunchArgument(
        'hedef_navsat_topic', default_value='',
        description='Takip dugumunun su anki hedefi (entegrasyon karari netlesince doldurulacak)')

    hss_kacinma_node = Node(
        package='hss_kacinma',
        executable='hss_kacinma_node',
        name='hss_kacinma_node',
        output='screen',
        parameters=[{
            'bolgeler_dosyasi': LaunchConfiguration('bolgeler_dosyasi'),
            'own_navsat_topic': LaunchConfiguration('own_navsat_topic'),
            'hedef_navsat_topic': LaunchConfiguration('hedef_navsat_topic'),
        }],
    )

    hss_ui_koprusu = Node(
        package='hss_kacinma',
        executable='hss_ui_koprusu',
        name='hss_ui_koprusu',
        output='screen',
    )

    return LaunchDescription([
        bolgeler_dosyasi_arg,
        own_navsat_topic_arg,
        hedef_navsat_topic_arg,
        hss_kacinma_node,
        hss_ui_koprusu,
    ])
