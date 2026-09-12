#!/usr/bin/env python3
"""hss_kacinma_node
------------------
Aktif HSS (Hava Savunma Sistemi) bolgelerine karsi kacinma katmani.

NE ICIN VAR
-----------
takip_ws / ucak_takip_ws'teki uav_takip_node "nereye ucayim" sorusunu
cozuyor (lider takibi ya da normal waypoint gorevi). Bu dugum ONU
DEGISTIRMEZ -- ayri bir surec/dugum olarak yaninda calisir ve SADECE
"bu hedef guvenli mi, degilse en yakin guvenli alternatif ne" sorusuna
cevap arar.

Entegrasyon noktasi (bkz. CLAUDE.md #50) heniz KESINLESMEDI: uav_takip_node
uzerinde kucuk bir degisiklik mi (onerilen guvenli hedefi dinleyip kendi
hedefinin yerine kullanma), yoksa bu dugumun dogrudan mavros setpoint'ine
mi yazacagi (ikisi ayni anda yazarsa CATISMA olur) -- bu bir MIMARI KARAR,
CLAUDE.md kural 38 geregi kullaniciyla konusulup netlesecek. Bu yuzden
asagida guvenli/onerilen hedef bir TOPIC olarak yayinlaniyor (pasif,
kimseyi bypass etmiyor); takip dugumune baglanti bu karar netlesince
eklenecek.

VERI AKISI (planlanan)
-----------------------
    kendi konum (NavSatFix)          hss_bolgeleri.json / aktivasyon kaynagi
              |                                    |
              +------------------+-----------------+
                                 v
                        hss_kacinma_node
                                 |
              +------------------+------------------+
              v                                     v
    hss_kacinma/durum (JSON, String)      hss_kacinma/onerilen_hedef (NavSatFix)
        (UI koprusu + log icin)             (henuz hic tuketen yok -- TODO)

KACINMA ALGORITMASI: BURADA YOK
--------------------------------
`_guvenli_hedef_hesapla()` kasitli olarak bos/placeholder. Hangi yontemin
kullanilacagi (teget etrafindan dolanma, potansiyel alan, kisa mesafeli
replanlama...) CLAUDE.md #40 (tahmin etme) geregi kullanicidan gelecek bir
mimari karar -- bu dosyaya bir varsayim yazip ilerlemek yaris gunu sokulmesi
gereken yanlis bir davranisi gomebilir.
"""

import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from hss_kacinma.hss_bolge import HssBolgesi, HssDurumu


def bolgeleri_dosyadan_yukle(yol):
    """hss_bolgeleri.json okuyup HssBolgesi listesine cevirir.

    NEDEN JSON DOSYA (ROS parametresi degil): ROS 2 parametreleri
    liste-icinde-sozluk (list-of-dict) yapisini desteklemiyor. Proje zaten
    ayni deseni ucak_takip_ws/config/sunucu.json'da kullaniyor -- tutarlilik
    icin ayni yontem secildi (bkz. sunucu_koprusu.py: ayar_yukle)."""
    if not yol or not os.path.exists(yol):
        return []
    with open(yol) as f:
        veri = json.load(f)
    bolgeler = []
    for b in veri.get('bolgeler', []):
        bolgeler.append(HssBolgesi(
            isim=b['isim'],
            merkez_lat=float(b['merkez_lat']),
            merkez_lon=float(b['merkez_lon']),
            yaricap_m=float(b['yaricap_m']),
            guvenlik_payi_m=float(b.get('guvenlik_payi_m', 0.0)),
            aktif=bool(b.get('aktif', True)),
        ))
    return bolgeler


class HssKacinmaNode(Node):

    def __init__(self):
        super().__init__('hss_kacinma_node')

        self.declare_parameter('bolgeler_dosyasi', '')
        self.declare_parameter('own_navsat_topic', 'uav1/mavros/global_position/global')
        self.declare_parameter('durum_topic', 'hss_kacinma/durum')
        self.declare_parameter('onerilen_hedef_topic', 'hss_kacinma/onerilen_hedef')
        # Rotanin (su anki konum -> mevcut hedef) bir HSS bolgesini kesip
        # kesmedigini kontrol edebilmek icin takip dugumunun hedefini de
        # dinlememiz gerekiyor. Hangi topic/mesaj tipinin kullanilacagi
        # (uav_takip_node'un debug_topic'i mi, ayri bir arayuz mu) entegrasyon
        # karariyla birlikte netlesecek -- simdilik parametre olarak acik
        # birakildi, bos ise sadece "su an icindeyim/degilim" kontrolu yapilir.
        self.declare_parameter('hedef_navsat_topic', '')
        self.declare_parameter('degerlendirme_hz', 5.0)

        bolgeler_dosyasi = self.get_parameter('bolgeler_dosyasi').value
        own_navsat_topic = self.get_parameter('own_navsat_topic').value
        durum_topic = self.get_parameter('durum_topic').value
        onerilen_hedef_topic = self.get_parameter('onerilen_hedef_topic').value
        hedef_navsat_topic = self.get_parameter('hedef_navsat_topic').value
        degerlendirme_hz = float(self.get_parameter('degerlendirme_hz').value)

        self.bolgeler = bolgeleri_dosyadan_yukle(bolgeler_dosyasi)
        if not self.bolgeler:
            self.get_logger().warn(
                f"HSS bolge dosyasi bos/okunamadi ('{bolgeler_dosyasi}'). "
                f"Kacinma dugumu calisir ama HICBIR bolgeyi degerlendirmez.")

        self.own_lat = None
        self.own_lon = None
        self.hedef_lat = None
        self.hedef_lon = None

        self.own_navsat_sub = self.create_subscription(
            NavSatFix, own_navsat_topic, self._own_navsat_cb, qos_profile_sensor_data)
        if hedef_navsat_topic:
            self.hedef_navsat_sub = self.create_subscription(
                NavSatFix, hedef_navsat_topic, self._hedef_navsat_cb, qos_profile_sensor_data)
        else:
            self.hedef_navsat_sub = None

        self.durum_pub = self.create_publisher(String, durum_topic, 10)
        self.onerilen_hedef_pub = self.create_publisher(NavSatFix, onerilen_hedef_topic, 10)

        self.create_timer(1.0 / max(degerlendirme_hz, 0.1), self._degerlendir_tick)

        self.get_logger().info(
            f"Baslatildi. {len(self.bolgeler)} HSS bolgesi yuklendi | "
            f"kendi konum: '{own_navsat_topic}' | hedef konum: "
            f"'{hedef_navsat_topic or '(baglanmadi)'}' | "
            f"durum -> '{durum_topic}' | onerilen hedef -> '{onerilen_hedef_topic}'")

    # ---------- abonelikler ----------

    def _own_navsat_cb(self, msg: NavSatFix):
        self.own_lat = msg.latitude
        self.own_lon = msg.longitude

    def _hedef_navsat_cb(self, msg: NavSatFix):
        self.hedef_lat = msg.latitude
        self.hedef_lon = msg.longitude

    # ---------- degerlendirme ----------

    def _mevcut_durumu_hesapla(self) -> HssDurumu:
        durum = HssDurumu()
        if self.own_lat is None or self.own_lon is None:
            return durum

        for bolge in self.bolgeler:
            if not bolge.aktif:
                continue
            mesafe = bolge.nokta_mesafesi_m(self.own_lat, self.own_lon) - bolge.efektif_yaricap_m
            durum.en_yakin_mesafe_m = min(durum.en_yakin_mesafe_m, mesafe)

            if bolge.icinde_mi(self.own_lat, self.own_lon):
                durum.ihlal_edilen.append(bolge.isim)
                continue

            if (self.hedef_lat is not None and self.hedef_lon is not None
                    and bolge.dogru_parcasi_kesisir_mi(
                        self.own_lat, self.own_lon, self.hedef_lat, self.hedef_lon)):
                durum.risk_altinda.append(bolge.isim)

        return durum

    def _guvenli_hedef_hesapla(self, durum: HssDurumu):
        """Aktif bir ihlal/risk varsa guvenli bir alternatif hedef doner.

        BILEREK BOS. Kacinma algoritmasi henuz secilmedi (bkz. modul
        docstring'i). Once dugumun geri kalani (bolge yukleme, ihlal/risk
        tespiti, UI'a durum yayini) dogrulanacak; algoritma secildikten
        sonra bu fonksiyon doldurulacak.
        """
        if durum.guvenli_mi:
            return None
        self.get_logger().warn(
            'HSS ihlali/riski tespit edildi ama kacinma algoritmasi henuz '
            'secilmedi -- guvenli hedef ONERILEMIYOR. '
            f'ihlal={durum.ihlal_edilen} risk={durum.risk_altinda}',
            throttle_duration_sec=5.0)
        return None

    def _degerlendir_tick(self):
        durum = self._mevcut_durumu_hesapla()

        mesafe = None if math.isinf(durum.en_yakin_mesafe_m) else round(durum.en_yakin_mesafe_m, 1)
        mesaj = String()
        mesaj.data = json.dumps({
            'guvenli': durum.guvenli_mi,
            'ihlal_edilen': durum.ihlal_edilen,
            'risk_altinda': durum.risk_altinda,
            'en_yakin_mesafe_m': mesafe,
        })
        self.durum_pub.publish(mesaj)

        onerilen = self._guvenli_hedef_hesapla(durum)
        if onerilen is not None:
            lat, lon = onerilen
            hedef = NavSatFix()
            hedef.header.stamp = self.get_clock().now().to_msg()
            hedef.header.frame_id = 'wgs84'
            hedef.latitude = lat
            hedef.longitude = lon
            self.onerilen_hedef_pub.publish(hedef)


def main():
    rclpy.init()
    dugum = HssKacinmaNode()
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        dugum.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
