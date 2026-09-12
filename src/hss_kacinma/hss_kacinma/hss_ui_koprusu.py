#!/usr/bin/env python3
"""hss_ui_koprusu
----------------
UI/GCS gelistiricisi icin HSS durumunu disariya acan koprü.

NEDEN AYRI BIR DUGUM (hss_kacinma_node'a gomulmedi)
----------------------------------------------------
ucak_takip_ws/sunucu_koprusu.py deseninin AYNISI, yonu ters: orada
DIS DUNYA -> ROS koprusu vardi (yarisma sunucusu -> mavros mesajlari).
Burada ROS -> DIS DUNYA koprusu lazim: hss_kacinma_node'un urettigi durumu,
UI'i yazan kisinin ROS'a hic dokunmadan tuketebilecegi bir bicimde disari
vermek.

Cekirdek kacinma mantigini (hss_kacinma_node) UI transport'undan AYRI
tutuyoruz ki:
  - UI tarafi HTTP/WebSocket/dosya gibi bir seye gecerse kacinma dugumune
    dokunulmasin (arayuz degisikligi, karar mantigini etkilemez).
  - Kacinma dugumu UI hic calismasa da (yarisma sunucusu kopse, UI
    cokse) bagimsiz calismaya devam etsin -- emniyet katmani UI'a
    bagimli olmamali.

TASIMA YONTEMI: HENUZ SECILMEDI
--------------------------------
UI gelistiricisiyle konusulacak asil soru bu. Adaylar:
  - Basit bir HTTP sunucusu (GET /durum -> JSON) -- UI hangi dilde/
    framework'te yazilirsa yazilsin calisir, ROS bilmesi gerekmez.
  - WebSocket -- UI'in ani degisiklikleri (yeni ihlal) push olarak
    almasi gerekiyorsa daha uygun.
  - rosbridge_suite (ROS -> WebSocket/JSON standart koprusu) -- hazir
    ve test edilmis ama ekstra bagimlilik.

Asagidaki iskelet SADECE ROS tarafini (durum'u dinleyip normallestirme)
kurar ve konsola/log'a yazar; gercek disa-aktarim (HTTP/WS) UI
gelistiricisiyle yontem netlesince eklenecek (bkz. CLAUDE.md #38 --
bu bir mimari karar, tek tarafli varsayilmadi).
"""

import json

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from sensor_msgs.msg import NavSatFix


class HssUiKoprusu(Node):

    def __init__(self):
        super().__init__('hss_ui_koprusu')

        self.declare_parameter('durum_topic', 'hss_kacinma/durum')
        self.declare_parameter('onerilen_hedef_topic', 'hss_kacinma/onerilen_hedef')

        durum_topic = self.get_parameter('durum_topic').value
        onerilen_hedef_topic = self.get_parameter('onerilen_hedef_topic').value

        self.son_durum = None
        self.son_onerilen_hedef = None

        self.durum_sub = self.create_subscription(
            String, durum_topic, self._durum_cb, 10)
        self.onerilen_hedef_sub = self.create_subscription(
            NavSatFix, onerilen_hedef_topic, self._onerilen_hedef_cb, 10)

        self.get_logger().info(
            f"Baslatildi. Dinleniyor: '{durum_topic}', '{onerilen_hedef_topic}'. "
            f"Disa-aktarim yontemi (HTTP/WebSocket) henuz eklenmedi -- "
            f"su an sadece log'a yaziyor.")

    def _durum_cb(self, msg: String):
        try:
            self.son_durum = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'hss_kacinma/durum JSON parse hatasi: {e}')
            return
        self.get_logger().info(f'HSS durum: {self.son_durum}', throttle_duration_sec=2.0)
        # TODO: UI gelistiricisiyle karara baglanan disa-aktarim yontemine gore
        # (orn. self._http_sunucu.guncelle(self.son_durum)) burada yayinla.

    def _onerilen_hedef_cb(self, msg: NavSatFix):
        self.son_onerilen_hedef = {'lat': msg.latitude, 'lon': msg.longitude}
        self.get_logger().info(f'Onerilen guvenli hedef: {self.son_onerilen_hedef}')
        # TODO: yukaridaki ile ayni -- disa-aktarim yontemi netlesince eklenecek.


def main():
    rclpy.init()
    dugum = HssUiKoprusu()
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        dugum.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
