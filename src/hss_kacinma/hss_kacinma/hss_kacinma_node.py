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

Entegrasyon noktasi (uav_takip_node'un bu dugumun onerdigi hedefi dinleyip
KULLANMASI) HENUZ YAPILMADI -- o, uav_takip_node'a kucuk bir dokunus
gerektiren AYRI bir adim (bkz. CLAUDE.md #38, arayuz degisikligi). Bu
dugum simdilik onerilen hedefi PASIF bir topic olarak yayinliyor.

IKI CALISMA MODU (kullanicidan gelen istek: "duz kacinma" + "takip kacinma")
-----------------------------------------------------------------------
Ikisi de AYNI algoritma, tek fark hedefin NEREDEN geldigi:

  DUZ KACINMA   : normal waypoint gorevinde, sabit bir hedefe (`duz_hedef_lat/
                  lon` parametreleri) gidilirken HSS'lerden kacinilir.
  TAKIP KACINMA : `hedef_navsat_topic` parametresi doluysa, o topic'ten
                  gelen (surekli hareket eden -- lider takibinin HSS'den
                  HABERSIZ hesapladigi yuva/trail-slot noktasi) hedefe
                  giderken kacinilir.

`hedef_navsat_topic` bos degilse TAKIP modu, boşsa ve `duz_hedef_lat/lon`
tanimliysa DUZ modu aktif olur (bkz. `_hedef_belirle`).

KACINMA ALGORITMASI: Theta* + histerezis
-----------------------------------------
Kullanici ile konusulup NETLESEN karar (bkz. CLAUDE.md #50, artik
guncellendi): Theta* (izgara tabanli, gorus hatti/any-angle -- A*'in
ürettigi gereksiz zikzaklari önler, sabit kanadin fiziksel olarak
uçabileceğine çok daha yakın bir rota üretir).

Gercek algoritma + histerezis mantigi hss_theta_star.py'de (ROS'suz, ayrica
birim testli -- bkz. test/test_hss_theta_star.py). Histerezis NEDEN var:
simetrik bir engelde sag/sol dolanma esit maliyette olabilir; her turu
sifirdan planlayan bir sistem bu durumda ufak bir sayisal farkla taraf
degistirip ucagi savurabilir (interaktif bir demoda GERCEKTEN gozlemlendi).
Cozum: aramaya "bir onceki turun rotasindan ne kadar uzak" diye kucuk bir
maliyet cezasi eklemek -- bu GUVENLIGI hic etkilemez (blocked() kontrolu
mutlak kalir), sadece ACIK/guvenli secenekler arasinda kararliligi artirir.

TEK SETPOINT MANTIGI (onemli)
------------------------------
Ucaga tum hesaplanan rota degil, rotanin uzerinde "1 replan turu boyunca
kac metre yol alacaksak o kadar ileri"deki TEK nokta gonderiliyor
(`yolda_nokta`, `seyir_hizi_mps / replan_hz`). Boylece ArduPilot'un kendi
navigasyonu (duz cizgi/L1) o tek noktaya ucar; bir sonraki turda pozisyon
guncellenip rota YENIDEN hesaplanir. Bu, uav_takip_node'un mevcut
yavas-dongu (1 Hz lider verisi) + hizli-dongu (10 Hz attitude) ayrimiyla
ayni felsefede.

VERI AKISI
-----------
    kendi konum (NavSatFix)     hss_bolgeleri.json / aktivasyon      hedef (DUZ: sabit param
              |                 kaynagi (aktif/pasif anlik degisir)  / TAKIP: subscribe)
              |                                    |                        |
              +------------------+-----------------+------------------------+
                                 v
                        hss_kacinma_node
                                 |
              +------------------+------------------+
              v                                     v
    hss_kacinma/durum (JSON, String)      hss_kacinma/onerilen_hedef (NavSatFix)
        (UI koprusu + log icin)             (uav_takip_node'a baglanti: TODO)
"""

import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from hss_kacinma.hss_bolge import HssBolgesi, HssDurumu, _lat_lon_uret, _yerel_metre
from hss_kacinma.hss_theta_star import theta_star_rota, yolda_nokta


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
        # Bos ise DUZ KACINMA modu (duz_hedef_lat/lon kullanilir); doluysa
        # TAKIP KACINMA modu (bu topic'ten gelen -- HSS'den habersiz
        # hesaplanmis -- hedefe kacinarak gidilir). Bkz. modul docstring'i.
        self.declare_parameter('hedef_navsat_topic', '')
        self.declare_parameter('duz_hedef_lat', math.nan)
        self.declare_parameter('duz_hedef_lon', math.nan)
        self.declare_parameter('durum_hz', 5.0)
        # Replan, durum'dan AYRI ve daha yavas -- gercek sistemde lider/
        # telemetri verisiyle ayni kadans (1 Hz). Durum (ihlal/risk raporu)
        # ucuz oldugu icin daha sik calisabilir; replan (Theta* aramasi)
        # pahali olmasa da gereksiz yere daha sik calistirmanin faydasi yok.
        self.declare_parameter('replan_hz', 1.0)
        self.declare_parameter('seyir_hizi_mps', 15.0)
        self.declare_parameter('hucre_m', 15.0)
        self.declare_parameter('pay_hucre', 3)
        self.declare_parameter('histerezis_aktif', True)
        self.declare_parameter('histerezis_agirligi', 0.35)

        bolgeler_dosyasi = self.get_parameter('bolgeler_dosyasi').value
        own_navsat_topic = self.get_parameter('own_navsat_topic').value
        durum_topic = self.get_parameter('durum_topic').value
        onerilen_hedef_topic = self.get_parameter('onerilen_hedef_topic').value
        hedef_navsat_topic = self.get_parameter('hedef_navsat_topic').value
        durum_hz = float(self.get_parameter('durum_hz').value)
        replan_hz = float(self.get_parameter('replan_hz').value)

        self.duz_hedef_lat = float(self.get_parameter('duz_hedef_lat').value)
        self.duz_hedef_lon = float(self.get_parameter('duz_hedef_lon').value)
        self.seyir_hizi_mps = float(self.get_parameter('seyir_hizi_mps').value)
        self.replan_hz = replan_hz
        self.hucre_m = float(self.get_parameter('hucre_m').value)
        self.pay_hucre = int(self.get_parameter('pay_hucre').value)
        self.histerezis_aktif = bool(self.get_parameter('histerezis_aktif').value)
        self.histerezis_agirligi = float(self.get_parameter('histerezis_agirligi').value)

        self.bolgeler = bolgeleri_dosyadan_yukle(bolgeler_dosyasi)
        if not self.bolgeler:
            self.get_logger().warn(
                f"HSS bolge dosyasi bos/okunamadi ('{bolgeler_dosyasi}'). "
                f"Kacinma dugumu calisir ama HICBIR bolgeyi degerlendirmez.")

        self.own_lat = None
        self.own_lon = None
        self.hedef_lat = None
        self.hedef_lon = None
        # Histerezis referansi: bir onceki BASARILI replan'in rotasi,
        # (lat, lon) cifti listesi olarak. Metre yerine lat/lon saklaniyor
        # cunku yerel duzlemin orijini (own_lat/own_lon) HER TURDA kayiyor
        # (ucak hareket ediyor) -- lat/lon saklamak bu kaymadan bagimsiz,
        # tek dogru referans kaynagi.
        self._onceki_yol_lat_lon = None

        self.own_navsat_sub = self.create_subscription(
            NavSatFix, own_navsat_topic, self._own_navsat_cb, qos_profile_sensor_data)
        if hedef_navsat_topic:
            self.hedef_navsat_sub = self.create_subscription(
                NavSatFix, hedef_navsat_topic, self._hedef_navsat_cb, qos_profile_sensor_data)
        else:
            self.hedef_navsat_sub = None

        self.durum_pub = self.create_publisher(String, durum_topic, 10)
        self.onerilen_hedef_pub = self.create_publisher(NavSatFix, onerilen_hedef_topic, 10)

        self.create_timer(1.0 / max(durum_hz, 0.1), self._degerlendir_tick)
        self.create_timer(1.0 / max(replan_hz, 0.1), self._replan_tick)

        mod = ('TAKIP (' + hedef_navsat_topic + ')' if hedef_navsat_topic
               else ('DUZ (' + f'{self.duz_hedef_lat:.6f},{self.duz_hedef_lon:.6f}' + ')'
                     if not math.isnan(self.duz_hedef_lat) else 'YOK (hedef tanimlanmadi)'))
        self.get_logger().info(
            f"Baslatildi. {len(self.bolgeler)} HSS bolgesi yuklendi | mod={mod} | "
            f"kendi konum: '{own_navsat_topic}' | durum -> '{durum_topic}' "
            f"({durum_hz} Hz) | onerilen hedef -> '{onerilen_hedef_topic}' ({replan_hz} Hz) | "
            f"histerezis={'acik' if self.histerezis_aktif else 'kapali'}")

    # ---------- abonelikler ----------

    def _own_navsat_cb(self, msg: NavSatFix):
        self.own_lat = msg.latitude
        self.own_lon = msg.longitude

    def _hedef_navsat_cb(self, msg: NavSatFix):
        self.hedef_lat = msg.latitude
        self.hedef_lon = msg.longitude

    # ---------- hedef cozumleme (duz vs takip) ----------

    def _hedef_belirle(self):
        """Su anki hedefi dondurur: (lat, lon) ya da hedef yoksa None.

        TAKIP modu (hedef_navsat_topic dolu) DUZ moddan (duz_hedef_lat/lon)
        ONCELIKLIDIR -- ikisi ayni anda konfigure edilmisse takip modu
        kazanir (hangi gorevde oldugumuzu asil belirleyen sey takip
        dugumunun aktif olup olmamasi; DUZ parametreleri sadece takip
        yokken/kapaliyken bir varsayilan gorev hedefi saglar)."""
        if self.hedef_navsat_sub is not None and self.hedef_lat is not None and self.hedef_lon is not None:
            return self.hedef_lat, self.hedef_lon
        if not math.isnan(self.duz_hedef_lat) and not math.isnan(self.duz_hedef_lon):
            return self.duz_hedef_lat, self.duz_hedef_lon
        return None

    # ---------- durum (ucuz, sik) ----------

    def _mevcut_durumu_hesapla(self) -> HssDurumu:
        durum = HssDurumu()
        if self.own_lat is None or self.own_lon is None:
            return durum

        hedef = self._hedef_belirle()

        for bolge in self.bolgeler:
            if not bolge.aktif:
                continue
            mesafe = bolge.nokta_mesafesi_m(self.own_lat, self.own_lon) - bolge.efektif_yaricap_m
            durum.en_yakin_mesafe_m = min(durum.en_yakin_mesafe_m, mesafe)

            if bolge.icinde_mi(self.own_lat, self.own_lon):
                durum.ihlal_edilen.append(bolge.isim)
                continue

            if hedef is not None and bolge.dogru_parcasi_kesisir_mi(
                    self.own_lat, self.own_lon, hedef[0], hedef[1]):
                durum.risk_altinda.append(bolge.isim)

        return durum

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

    # ---------- replan (Theta*, daha yavas) ----------

    def _replan_tick(self):
        if self.own_lat is None or self.own_lon is None:
            return
        hedef = self._hedef_belirle()
        if hedef is None:
            return
        hedef_lat, hedef_lon = hedef

        aktif_bolgeler = [b for b in self.bolgeler if b.aktif]
        if not aktif_bolgeler:
            # Kacinilacak hicbir sey yok -- dogrudan hedefi oner, Theta*
            # aramasina gerek yok. Histerezis referansini da temizle: eski
            # bir dolanma rotasi artik anlamsiz, bir sonraki HSS aktivasyonunda
            # onu "onceki rota" sanip yanlis yone cekmesin.
            self._onceki_yol_lat_lon = None
            self._hedefi_yayinla(hedef_lat, hedef_lon)
            return

        # Yerel duzlem: her turda ORIJIN = kendi konumumuz. Ucak hareket
        # ettikce orijin kaydigi icin onceki_yol'u lat/lon'dan bu turun
        # duzlemine YENIDEN projekte ediyoruz (bkz. __init__ yorumu).
        baslangic_m = (0.0, 0.0)
        hedef_m = _yerel_metre(hedef_lat, hedef_lon, self.own_lat, self.own_lon)
        engeller_m = [
            (*_yerel_metre(b.merkez_lat, b.merkez_lon, self.own_lat, self.own_lon),
             b.efektif_yaricap_m)
            for b in aktif_bolgeler
        ]
        onceki_yol_m = None
        if self.histerezis_aktif and self._onceki_yol_lat_lon:
            onceki_yol_m = [
                _yerel_metre(lat, lon, self.own_lat, self.own_lon)
                for (lat, lon) in self._onceki_yol_lat_lon
            ]

        sonuc = theta_star_rota(
            baslangic_m, hedef_m, engeller_m,
            hucre_m=self.hucre_m, pay_hucre=self.pay_hucre,
            onceki_yol_m=onceki_yol_m,
            histerezis_agirligi=(self.histerezis_agirligi if self.histerezis_aktif else 0.0))

        if sonuc.yol_m is None:
            # GUVENLIK: sessizce eski/gecersiz bir nokta yayinlamak yerine
            # SESSIZ KALIYORUZ -- takip dugumu zaten "yeni hedef gelmezse"
            # kendi eski hedefini/failsafe davranisini koruyor (bkz.
            # uav_takip_node leader_timeout_s ile ayni felsefe). Eski
            # onceki_yol'u da BOZMUYORUZ (belki bir sonraki turda, konum
            # biraz degisince tekrar bulunabilir bir rota olur).
            self.get_logger().error(
                f'HSS KACINMA: guvenli rota BULUNAMADI ({len(aktif_bolgeler)} aktif bolge). '
                f'own=({self.own_lat:.6f},{self.own_lon:.6f}) hedef=({hedef_lat:.6f},{hedef_lon:.6f}). '
                f'Onerilen hedef YAYINLANMIYOR.',
                throttle_duration_sec=3.0)
            return

        self._onceki_yol_lat_lon = [
            _lat_lon_uret(e, n, self.own_lat, self.own_lon) for (e, n) in sonuc.yol_m
        ]

        seyir_mesafesi_m = self.seyir_hizi_mps / max(self.replan_hz, 0.1)
        nokta_m = yolda_nokta(sonuc.yol_m, seyir_mesafesi_m)
        nokta_lat, nokta_lon = _lat_lon_uret(nokta_m[0], nokta_m[1], self.own_lat, self.own_lon)

        self.get_logger().info(
            f'HSS kacinma: {len(aktif_bolgeler)} aktif bolge | {sonuc.incelenen_hucre} '
            f'hucre incelendi (hucre={sonuc.hucre_m:.1f} m) -> onerilen '
            f'({nokta_lat:.6f},{nokta_lon:.6f})',
            throttle_duration_sec=2.0)
        self._hedefi_yayinla(nokta_lat, nokta_lon)

    def _hedefi_yayinla(self, lat, lon):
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
