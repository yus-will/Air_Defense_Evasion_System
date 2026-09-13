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

Entegrasyon: uav_takip_node bu dugumun onerdigi hedefi
`hss_onerilen_hedef_topic` uzerinden dinler ve `hss_kacinma_aktif:=true`
iken kendi hesapladigi hedefin yerine kullanir (bayatlama korumasiyla --
bkz. `hss_hedef_bayatlama_s`). Parametre varsayilani KAPALI: bu dugum
calismiyorken takip davranisi hic degismez.

NOT (canli SITL testinde bulunan hatalarin duzeltmesi -- ayrintili
gerekce hss_theta_star.py'de ve uav_takip_node.py'de): bu entegrasyonun
gercekten ise yaramasi icin uav_takip_node'da SADECE GUIDED hedefini
degil, ayni zamanda attitude/pursuit kontrol dongusunu de HSS'e gore
kaydirmak gerekti -- bkz. o dosyadaki 'HSS KACINMA' yorumlari.

BOLGE DOSYASI CALISIRKEN DEGISEBILIR (canli yeniden yukleme)
------------------------------------------------------------
Bolgeler arayuzlerden (hss_harita / hss_bolge_duzenleyici) ucus sirasinda
eklenip kaldiriliyor. Dugum `bolgeler_dosyasi`ni `bolge_yenileme_hz`
sikliginda stat'layip degistiyse yeniden okur; dugumu yeniden baslatmak
GEREKMEZ (yeniden baslatmak, tam da bolgelerin degistigi anda ucagi
kacinmasiz birakirdi). Arayuzler dosyayi atomik yazar
(hss_bolge.bolge_dosyasi_yaz), yani yarim bir dosya okunmasi mumkun
degildir. Dosya yine de bozuk/silinmis olursa MEVCUT bolge listesi korunur
-- bir dosya hatasi asla kacinmayi kapatmaz (bkz. `_bolgeleri_tazele`).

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

TEK SETPOINT MANTIGI (onemli -- canli SITL testinde bulunan bir hatanin
duzeltmesinden sonraki hali)
------------------------------
Ucaga tum hesaplanan rota degil, rotanin uzerinde TEK bir nokta
gonderiliyor. Bu nokta IKI SEYE gore secilir, ikisi de KRITIK:

  1. NE KADAR ILERI: `yayin_ufuk_s` parametresine gore (`replan_hz`'e
     DEGIL!). Bu ikisi FARKLI seyler -- replan_hz bu dugumun rota
     hesaplama sikligi, ama onerilen hedefi FIILEN kullanan uav_takip_node
     FCU'ya cok daha SEYREK yeni komut gonderiyor (varsayilan
     reposition_interval_s=3.0). Nokta sadece "1 replan turu" kadar (orn.
     7.5m) ileriye konursa, ucak oraya ~yarim saniyede ulasip/gecip kalan
     ~2.5 saniye boyunca ESKI yonde surukleniyor -- CANLI TESTTE TAM DA
     bu yuzden bir HSS bolgesine giriyordu. yayin_ufuk_s bunu tuketicinin
     gercek komut araligina gore ayarlar (bkz. `guvenli_ileri_nokta`).
  2. NEREYE KADAR GUVENLI: `guvenli_ileri_nokta`, rota uzerinde SADECE
     baslangictan (ucagin su anki konumundan) GORUS HATTI hala acik olan
     en uzak noktayi doner -- rota bir donusten geciyorsa, donusun
     OTESINE (engelin arkasina) GECMEZ. Eskiden kullanilan `yolda_nokta`
     SADECE mesafeye bakiyordu; donusun arkasina duson bir nokta,
     ArduPilot'un oraya DUZ CIZGIYLE gitmesi yuzunden (rotanin kendisi
     degil, ona giden duz cizgi) engelin ortasindan gecebiliyordu.

Boylece ArduPilot'un kendi navigasyonu (duz cizgi/L1) o tek noktaya
GUVENLE ucar; bir sonraki (hizli) replan turunde pozisyon guncellenip
rota YENIDEN hesaplanir. Bu, uav_takip_node'un mevcut yavas-dongu (1 Hz
lider verisi) + hizli-dongu (10 Hz attitude) ayrimiyla ayni felsefede.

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
        (UI koprusu + log icin)              (uav_takip_node bunu dinler)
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
from hss_kacinma.hss_theta_star import (
    guvenli_ileri_nokta,
    nokta_poligon_icinde_mi,
    theta_star_rota,
)


def bolgeleri_dosyadan_yukle(yol):
    """hss_bolgeleri.json okuyup HssBolgesi listesine cevirir.

    NEDEN JSON DOSYA (ROS parametresi degil): ROS 2 parametreleri
    liste-icinde-sozluk (list-of-dict) yapisini desteklemiyor. Proje zaten
    ayni deseni ucak_takip_ws/config/sunucu.json'da kullaniyor -- tutarlilik
    icin ayni yontem secildi (bkz. sunucu_koprusu.py: ayar_yukle).

    HATALARI YUTMAZ: bozuk/eksik/okunamayan dosyada exception FIRLATIR
    (OSError / ValueError / KeyError / TypeError). Sessizce bos liste
    dondurmek, dosya izlemesi acikken "tum HSS bolgeleri kalkti" anlamina
    gelirdi -- cagiran taraf hatayi gorup ESKI listeyi korumali
    (bkz. HssKacinmaNode._bolgeleri_tazele)."""
    if not yol:
        return []
    with open(yol) as f:
        veri = json.load(f)
    if not isinstance(veri, dict):
        raise TypeError(f'JSON kokunde sozluk bekleniyordu, {type(veri).__name__} geldi')
    ham_bolgeler = veri.get('bolgeler', [])
    if not isinstance(ham_bolgeler, list):
        raise TypeError(f"'bolgeler' bir liste olmali, {type(ham_bolgeler).__name__} geldi")

    bolgeler = []
    for i, b in enumerate(ham_bolgeler):
        bolge = HssBolgesi(
            isim=str(b['isim']),
            merkez_lat=float(b['merkez_lat']),
            merkez_lon=float(b['merkez_lon']),
            yaricap_m=float(b['yaricap_m']),
            guvenlik_payi_m=float(b.get('guvenlik_payi_m', 0.0)),
            aktif=bool(b.get('aktif', True)),
        )
        # NaN/inf bir yariçap ya da koordinat, Theta* aramasini sessizce
        # bozar (her hucre "engelli" gorunur ya da hicbiri gorunmez) --
        # planlayiciya girmeden BURADA yakala.
        for alan in ('merkez_lat', 'merkez_lon', 'yaricap_m', 'guvenlik_payi_m'):
            deger = getattr(bolge, alan)
            if not math.isfinite(deger):
                raise ValueError(f"bolge[{i}] ('{bolge.isim}') alan '{alan}' sonlu degil: {deger}")
        if bolge.yaricap_m < 0.0 or bolge.guvenlik_payi_m < 0.0:
            raise ValueError(f"bolge[{i}] ('{bolge.isim}') negatif yaricap/guvenlik payi")
        bolgeler.append(bolge)
    return bolgeler


def alan_dosyadan_yukle(yol):
    """yarisma_alani.json (hss_harita_sunucusu'nun yazdigi) okuyup
    [(lat, lon), ...] kose listesine cevirir.

    Ayni dosya, hss_harita'nin arayuzunde CIZILIP kaydediliyor -- bkz.
    o dosyadaki '/api/alan' uc noktasi. AYNI HATA FELSEFESI: bozuk/eksik
    dosyada exception FIRLATIR, sessizce bos liste DONDURMEZ (cagiran
    taraf -- HssKacinmaNode._alani_tazele -- hatayi gorup ESKI sinirin
    korunmasina karar verir)."""
    if not yol:
        return []
    with open(yol) as f:
        veri = json.load(f)
    if not isinstance(veri, dict):
        raise TypeError(f'JSON kokunde sozluk bekleniyordu, {type(veri).__name__} geldi')
    ham_koseler = veri.get('koseler', [])
    if not isinstance(ham_koseler, list):
        raise TypeError(f"'koseler' bir liste olmali, {type(ham_koseler).__name__} geldi")

    koseler = []
    for i, k in enumerate(ham_koseler):
        lat = float(k['lat'])
        lon = float(k['lon'])
        if not (math.isfinite(lat) and math.isfinite(lon)):
            raise ValueError(f'kose[{i}] sonlu degil: lat={lat}, lon={lon}')
        koseler.append((lat, lon))
    return koseler


class HssKacinmaNode(Node):

    def __init__(self, **kwargs):
        # **kwargs -> rclpy Node: testlerin `parameter_overrides` ile dugumu
        # ROS CLI'siz kurabilmesi icin (CLAUDE.md #9: testability). Normal
        # calismada bos gecilir, davranis degismez.
        super().__init__('hss_kacinma_node', **kwargs)

        self.declare_parameter('bolgeler_dosyasi', '')
        # Yarisma alani siniri -- HSS bolgeleriyle AYNI Theta* aramasina
        # gercek bir kisit olarak dahil edilir (alanin DISI = engel, bkz.
        # hss_theta_star.theta_star_rota `sinir_koseleri`). Bos/3'ten az
        # koseli ise kisit tamamen yok sayilir (varsayilan davranis).
        self.declare_parameter('alan_dosyasi', '')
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
        # ONERILEN NOKTAYI NE KADAR ILERI YAYINLAYALIM (saniye cinsinden).
        #
        # KRITIK: bu, replan_hz ile AYNI SEY DEGIL (canli SITL testinde
        # bulunan bir hatanin duzeltmesi). replan_hz sadece BU DUGUMUN rota
        # hesaplama sikligi -- ama onerilen hedefi FIILEN kullanan tuketici
        # (uav_takip_node) FCU'ya yeni bir GUIDED komutu cok daha SEYREK
        # gonderiyor (varsayilan reposition_interval_s=3.0). Eskiden nokta
        # "seyir_hizi_mps / replan_hz" (orn. 15/2=7.5m) kadar ileriye
        # yerlestiriliyordu -- tuketici onu her 3 saniyede bir aldigi icin,
        # ucak o 7.5m'lik noktaya ~0.5s'de ulasip/gecip kalan ~2.5s boyunca
        # ESKI yonde sürüklenmeye devam ediyordu (canli testte TAM DA bu
        # yuzden bolgeye giriyordu). yayin_ufuk_s, noktayi TUKETICININ
        # gercek komut araligina gore ileri koyar (varsayilan 3.0 s ==
        # projenin standart reposition_interval_s'i) -- boylece nokta,
        # bir sonraki FCU komutuna kadar hala anlamli/guncel kalir.
        self.declare_parameter('yayin_ufuk_s', 3.0)
        self.declare_parameter('hucre_m', 15.0)
        self.declare_parameter('pay_hucre', 3)
        self.declare_parameter('histerezis_aktif', True)
        self.declare_parameter('histerezis_agirligi', 0.35)
        # Bolge dosyasinin CALISIRKEN yeniden okunma sikligi. Yarisma/test
        # sirasinda bolgeler arayuzden (hss_harita / hss_bolge_duzenleyici)
        # anlik degistiriliyor; dugumu yeniden baslatmak bu sirada ucagi
        # kacinmasiz birakir -- bu yuzden dosya canli izleniyor.
        # 0 => tamamen kapali (dosya sadece baslangicta okunur).
        self.declare_parameter('bolge_yenileme_hz', 2.0)

        self.bolgeler_dosyasi = self.get_parameter('bolgeler_dosyasi').value
        self.alan_dosya_yolu = self.get_parameter('alan_dosyasi').value
        own_navsat_topic = self.get_parameter('own_navsat_topic').value
        durum_topic = self.get_parameter('durum_topic').value
        onerilen_hedef_topic = self.get_parameter('onerilen_hedef_topic').value
        hedef_navsat_topic = self.get_parameter('hedef_navsat_topic').value
        durum_hz = float(self.get_parameter('durum_hz').value)
        replan_hz = float(self.get_parameter('replan_hz').value)
        bolge_yenileme_hz = float(self.get_parameter('bolge_yenileme_hz').value)

        self.duz_hedef_lat = float(self.get_parameter('duz_hedef_lat').value)
        self.duz_hedef_lon = float(self.get_parameter('duz_hedef_lon').value)
        self.seyir_hizi_mps = float(self.get_parameter('seyir_hizi_mps').value)
        self.yayin_ufuk_s = float(self.get_parameter('yayin_ufuk_s').value)
        self.replan_hz = replan_hz
        self.hucre_m = float(self.get_parameter('hucre_m').value)
        self.pay_hucre = int(self.get_parameter('pay_hucre').value)
        self.histerezis_aktif = bool(self.get_parameter('histerezis_aktif').value)
        self.histerezis_agirligi = float(self.get_parameter('histerezis_agirligi').value)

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

        # Bolge listesi TEK bir yoldan (_bolgeleri_tazele) yuklenir -- hem
        # baslangicta hem de calisma sirasinda. Boylece "baslangicta calisan
        # ama yeniden yuklemede bozulan" bir ayrisma olusmaz. Cagri bilerek
        # _onceki_yol_lat_lon tanimlandiktan SONRA: tazeleme fonksiyonu onu
        # sifirlayabiliyor, tanimsiz bir alana yazmasin.
        self.bolgeler = []
        self._dosya_imzasi = None
        self._son_okuma_hatasi = None
        self._bolgeleri_tazele(ilk_yukleme=True)

        # Yarisma alani siniri -- ayni desen, ayni nedenle (bkz. yukarisi).
        self.alan_koseleri = []
        self._alan_dosya_imzasi = None
        self._alan_son_okuma_hatasi = None
        self._alani_tazele(ilk_yukleme=True)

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
        if bolge_yenileme_hz > 0.0:
            self.create_timer(1.0 / bolge_yenileme_hz, self._bolge_yenileme_tick)

        mod = ('TAKIP (' + hedef_navsat_topic + ')' if hedef_navsat_topic
               else ('DUZ (' + f'{self.duz_hedef_lat:.6f},{self.duz_hedef_lon:.6f}' + ')'
                     if not math.isnan(self.duz_hedef_lat) else 'YOK (hedef tanimlanmadi)'))
        alan_durumu = (
            f'{len(self.alan_koseleri)} kose (aktif)' if len(self.alan_koseleri) >= 3 else 'yok')
        self.get_logger().info(
            f"Baslatildi. {len(self.bolgeler)} HSS bolgesi yuklendi | mod={mod} | "
            f"kendi konum: '{own_navsat_topic}' | durum -> '{durum_topic}' "
            f"({durum_hz} Hz) | onerilen hedef -> '{onerilen_hedef_topic}' ({replan_hz} Hz) | "
            f"histerezis={'acik' if self.histerezis_aktif else 'kapali'} | "
            f"bolge dosyasi canli izleme="
            f"{f'{bolge_yenileme_hz} Hz' if bolge_yenileme_hz > 0.0 else 'KAPALI'} | "
            f"yarisma alani siniri={alan_durumu}")

    # ---------- bolge dosyasi: canli yeniden yukleme ----------

    def _dosya_imzasi_al(self, yol):
        """Dosyanin 'degisti mi' imzasi: (mtime_ns, boyut). Yoksa None.

        NEDEN stat, inotify degil: inotify icin yeni bir bagimlilik
        (watchdog/pyinotify) gerekirdi (bkz. CLAUDE.md #37). Saniyede 2 kez
        tek bir stat() cagrisi olculebilir bir yuk degil; buna karsilik
        hicbir ek paket, hicbir ek thread getirmiyor.

        NEDEN mtime_ns VE boyut birlikte: bazi dosya sistemlerinde mtime
        cozunurlugu kaba olabiliyor; ayni saniye icinde yapilan iki kaydi
        ayirt edemeyebilir. Boyut bunu buyuk olcude kapatir, kalan kenar
        durumu da zaten bir sonraki turda yakalanir."""
        if not yol:
            return None
        try:
            st = os.stat(yol)
        except OSError:
            return None
        return (st.st_mtime_ns, st.st_size)

    def _bolgeleri_tazele(self, ilk_yukleme=False):
        """Dosya degistiyse bolgeleri yeniden yukler. Degisiklik varsa True.

        GUVENLIK DAVRANISI -- iki kritik karar:

        1. Dosya okunamaz/bozuksa (yarim yazim, elle bozulmus JSON, silinmis
           dosya) ESKI BOLGE LISTESI KORUNUR. Alternatifi -- listeyi
           bosaltmak -- ucagi sessizce "hic tehdit yok" moduna sokardi; bir
           dosya hatasi asla kacinmayi kapatmamali. Hata loglanir (ayni hata
           tekrar tekrar basilmaz) ve bir sonraki turda tekrar denenir.
        2. Bolge seti gercekten degistiyse histerezis referansi (onceki
           rota) TEMIZLENIR. O rota ESKI engel setine gore hesaplanmisti;
           yeni set altinda onu "tercih edilen taraf" saymak yanlis yone
           cekerdi. Guvenligi etkilemez (blocked() kontrolu mutlak), ama
           dogru olan referansi birakmak."""
        imza = self._dosya_imzasi_al(self.bolgeler_dosyasi)
        if not ilk_yukleme and imza == self._dosya_imzasi:
            return False

        if imza is None:
            # Dosya yok/erisilemiyor. Ilk yuklemede bu sadece "henuz bolge
            # tanimlanmamis" demek; calisma sirasinda ise dosyanin silinmesi
            # demek -- ki bu durumda mevcut bolgeleri BIRAKMIYORUZ (bkz. 1).
            self._dosya_imzasi = None
            if ilk_yukleme:
                self.get_logger().warn(
                    f"HSS bolge dosyasi bulunamadi ('{self.bolgeler_dosyasi}'). "
                    f"Kacinma dugumu calisir ama dosya olusana kadar HICBIR "
                    f"bolgeyi degerlendirmez.")
            elif self.bolgeler:
                self._hata_bildir(
                    f"HSS bolge dosyasi kayboldu ('{self.bolgeler_dosyasi}'). "
                    f"Mevcut {len(self.bolgeler)} bolge KORUNUYOR.")
            return False

        try:
            yeni = bolgeleri_dosyadan_yukle(self.bolgeler_dosyasi)
        except (OSError, ValueError, KeyError, TypeError) as e:
            # ValueError json.JSONDecodeError'i da kapsar. Imzayi GUNCELLEME:
            # boylece dosya duzelmese bile bir sonraki turda tekrar denenir
            # ve duzeldigi an yakalanir. Dugumu BURADA COKERTMIYORUZ: ayakta
            # kalan bir dugum dosya duzelir duzelmez kacinmaya devam eder,
            # coken bir dugum ise kesinlikle etmez.
            if ilk_yukleme:
                self._hata_bildir(
                    f"HSS bolge dosyasi BASLANGICTA okunamadi "
                    f"('{self.bolgeler_dosyasi}'): {e}. Dugum HICBIR bolgeyi "
                    f"degerlendirmeden calisiyor -- dosya duzeltilir duzeltilmez "
                    f"kendiliginden yuklenecek.")
            else:
                self._hata_bildir(
                    f"HSS bolge dosyasi okunamadi ('{self.bolgeler_dosyasi}'): {e}. "
                    f"Mevcut {len(self.bolgeler)} bolge KORUNUYOR.")
            return False

        self._dosya_imzasi = imza
        self._son_okuma_hatasi = None
        if not ilk_yukleme and yeni == self.bolgeler:
            # Dosyaya dokunulmus ama icerik ayni (orn. sadece yeniden
            # kaydedilmis). Histerezisi bosuna sifirlamanin anlami yok.
            return False

        eski_aktif = sum(1 for b in self.bolgeler if b.aktif)
        # Tek atomik yeniden baglama: okuyucu ya tamamen eski ya tamamen yeni
        # listeyi gorur, yari yamalak bir liste asla ortada kalmaz.
        self.bolgeler = yeni
        yeni_aktif = sum(1 for b in yeni if b.aktif)

        if ilk_yukleme:
            if not yeni:
                self.get_logger().warn(
                    f"HSS bolge dosyasi bos ('{self.bolgeler_dosyasi}'). "
                    f"Kacinma dugumu calisir ama HICBIR bolgeyi degerlendirmez.")
            return False

        self._onceki_yol_lat_lon = None
        self.get_logger().info(
            f'HSS bolgeleri YENIDEN YUKLENDI: {len(yeni)} bolge '
            f'({yeni_aktif} aktif, oncesinde {eski_aktif} aktif). '
            f'Histerezis referansi sifirlandi.')
        return True

    def _hata_bildir(self, mesaj):
        """Ayni dosya hatasini saniyede iki kez loglamamak icin: sadece hata
        METNI degistiginde bas. Susturmuyoruz -- tekrari kirpiyoruz."""
        if mesaj != self._son_okuma_hatasi:
            self._son_okuma_hatasi = mesaj
            self.get_logger().error(mesaj)

    def _alani_tazele(self, ilk_yukleme=False):
        """Yarisma alani sinir dosyasini `_bolgeleri_tazele` ile AYNI
        desende izler/yeniden yukler -- ayni sebeplerle (atomik yazim,
        hata durumunda ESKI sinirin korunmasi, degisiklikte histerezis
        sifirlanmasi). Alan artik SADECE gorsel degil -- Theta* aramasina
        gercek bir kisit olarak giriyor (bkz. hss_theta_star.py,
        `sinir_koseleri`), bu yuzden ayni ciddiyetle ele alinmali:
        3'ten az koseli/bozuk bir dosya "sinir kisiti yok" anlamina
        gelir (theta_star_rota bunu kendisi de kontrol eder, burada
        cift guvenlik)."""
        imza = self._dosya_imzasi_al(self.alan_dosya_yolu)
        if not ilk_yukleme and imza == self._alan_dosya_imzasi:
            return False

        if imza is None:
            self._alan_dosya_imzasi = None
            if not ilk_yukleme and self.alan_koseleri:
                self._alan_hata_bildir(
                    f"Yarisma alani dosyasi kayboldu ('{self.alan_dosya_yolu}'). "
                    f"Mevcut sinir ({len(self.alan_koseleri)} kose) KORUNUYOR.")
            return False

        try:
            yeni = alan_dosyadan_yukle(self.alan_dosya_yolu)
        except (OSError, ValueError, KeyError, TypeError) as e:
            if ilk_yukleme:
                self._alan_hata_bildir(
                    f"Yarisma alani dosyasi BASLANGICTA okunamadi "
                    f"('{self.alan_dosya_yolu}'): {e}. Sinir kisiti olmadan "
                    f"calisiliyor -- dosya duzeltilir duzeltilmez kendiliginden "
                    f"yuklenecek.")
            else:
                self._alan_hata_bildir(
                    f"Yarisma alani dosyasi okunamadi ('{self.alan_dosya_yolu}'): {e}. "
                    f"Mevcut sinir ({len(self.alan_koseleri)} kose) KORUNUYOR.")
            return False

        self._alan_dosya_imzasi = imza
        self._alan_son_okuma_hatasi = None
        if not ilk_yukleme and yeni == self.alan_koseleri:
            return False

        self.alan_koseleri = yeni
        if ilk_yukleme:
            return False

        self._onceki_yol_lat_lon = None
        self.get_logger().info(
            f'Yarisma alani siniri YENIDEN YUKLENDI: {len(yeni)} kose. '
            f'Histerezis referansi sifirlandi.')
        return True

    def _alan_hata_bildir(self, mesaj):
        if mesaj != self._alan_son_okuma_hatasi:
            self._alan_son_okuma_hatasi = mesaj
            self.get_logger().error(mesaj)

    def _bolge_yenileme_tick(self):
        self._bolgeleri_tazele()
        self._alani_tazele()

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

        if len(self.alan_koseleri) >= 3:
            own_m = (0.0, 0.0)
            sinir_m = [
                _yerel_metre(lat, lon, self.own_lat, self.own_lon)
                for (lat, lon) in self.alan_koseleri
            ]
            durum.alan_disinda = not nokta_poligon_icinde_mi(own_m, sinir_m)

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
            'alan_disinda': durum.alan_disinda,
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
        sinir_gecerli = len(self.alan_koseleri) >= 3
        if not aktif_bolgeler and not sinir_gecerli:
            # Kacinilacak hicbir sey yok (ne HSS bolgesi ne yarisma alani
            # siniri) -- dogrudan hedefi oner, Theta* aramasina gerek yok.
            # Histerezis referansini da temizle: eski bir dolanma rotasi
            # artik anlamsiz, bir sonraki aktivasyonda onu "onceki rota"
            # sanip yanlis yone cekmesin.
            #
            # DIKKAT: bu kisayol SADECE ikisi de yoksa alinir -- sadece
            # aktif_bolgeler bos diye kisayola girersek, sinir kisiti tek
            # basina varken (hic HSS bolgesi olmadan) sessizce YOK SAYILIRDI.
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
        # Yarisma alani siniri -- ayni yerel duzleme (own konum orijinli)
        # projekte edilip Theta*'ya HSS bolgeleriyle AYNI aramada, "alanin
        # DISI = engel" kisiti olarak veriliyor (bkz. hss_theta_star.py).
        sinir_koseleri_m = (
            [_yerel_metre(lat, lon, self.own_lat, self.own_lon)
             for (lat, lon) in self.alan_koseleri]
            if sinir_gecerli else None
        )
        onceki_yol_m = None
        if self.histerezis_aktif and self._onceki_yol_lat_lon:
            onceki_yol_m = [
                _yerel_metre(lat, lon, self.own_lat, self.own_lon)
                for (lat, lon) in self._onceki_yol_lat_lon
            ]

        sonuc = theta_star_rota(
            baslangic_m, hedef_m, engeller_m, sinir_koseleri=sinir_koseleri_m,
            hucre_m=self.hucre_m, pay_hucre=self.pay_hucre,
            onceki_yol_m=onceki_yol_m,
            histerezis_agirligi=(self.histerezis_agirligi if self.histerezis_aktif else 0.0))

        if sonuc.yol_m is None:
            # ARTIK SADECE IKI durumda buraya dusulur (bkz. theta_star_rota
            # docstring'i): (1) UCAGIN SU ANKI KONUMU zaten bir HSS
            # bolgesinin icinde -- ciddi bir alarm durumu, (2) hedef bir
            # bolgenin icinde VE bolgenin sinirina projekte edildikten
            # SONRA bile ulasilamiyor (pratikte cok nadir -- tamamen
            # kusatilmis). "Hedef bir bolgenin icinde" tek basina ARTIK
            # buraya DUSMUYOR -- theta_star_rota onu otomatik olarak en
            # yakin guvenli sinira projekte edip rota cikariyor (canli
            # SITL testinde bulunan bir hatanin duzeltmesi: eskiden bu
            # durumda burada SESSIZ KALINIYOR, uav_takip_node bayatlama
            # sonrasi HAM/kacinmasiz hedefe DONUYORDU -- yani TAM DA
            # kacinmaya calistigimiz noktaya uculuyordu).
            #
            # GUVENLIK: sessizce eski/gecersiz bir nokta yayinlamak yerine
            # SESSIZ KALIYORUZ -- takip dugumu artik bayatlama sonrasi SON
            # BILINEN GUVENLI onerisinde kalir, ham hedefe donmez (bkz.
            # uav_takip_node leader_navsat_callback). Eski onceki_yol'u da
            # BOZMUYORUZ (belki bir sonraki turda, konum biraz degisince
            # tekrar bulunabilir bir rota olur).
            self.get_logger().error(
                f'HSS KACINMA: guvenli rota BULUNAMADI ({len(aktif_bolgeler)} aktif bolge) -- '
                f'ucak TAMAMEN KUSATILMIS gorunuyor (ne mevcut konumdan cikis ne de hedefe '
                f'yaklasim mumkun). own=({self.own_lat:.6f},{self.own_lon:.6f}) '
                f'hedef=({hedef_lat:.6f},{hedef_lon:.6f}). Onerilen hedef YAYINLANMIYOR.',
                throttle_duration_sec=3.0)
            return

        if sonuc.kacis_modu:
            # Ucak ZATEN bir HSS bolgesinin icinde -- bu normal bir kacinma
            # degil, AKTIF BIR IHLAL. Gorev hedefi (hedef_lat/lon) bilerek
            # YOK SAYILIYOR (bkz. theta_star_rota) -- rota sadece bolgeden
            # cikisa gidiyor. Bunu ayri ve daha yuksek sesle (ERROR, kisa
            # throttle) logluyoruz ki bir operator/log-analizi bunu sonraki
            # normal kacinma turlarindan HEMEN ayirt edebilsin.
            self.get_logger().error(
                f'HSS IHLAL: ucak AKTIF BOLGE ICINDE -- gorev hedefi birakildi, '
                f'CIKISA yonlendiriliyor. own=({self.own_lat:.6f},{self.own_lon:.6f})',
                throttle_duration_sec=1.0)
        else:
            self._onceki_yol_lat_lon = [
                _lat_lon_uret(e, n, self.own_lat, self.own_lon) for (e, n) in sonuc.yol_m
            ]

        if sonuc.kacis_modu:
            # Kacis rotasi zaten dogrudan (2 nokta, engelin sinirinin HEMEN
            # DISINA projekte edilmis) -- guvenli_ileri_nokta'nin "baslangictan
            # gorus hatti acik mi" kontrolu burada YANLIS sonuc verir (baslangic
            # zaten engelin icinde, ilk adimda otomatik "kapali" cikar, 0
            # ilerleme donerdi). Aciliyet var: dogrudan CIKIS noktasinin
            # KENDISINI yayinla, kademeli ilerlemeye gerek yok.
            nokta_m = sonuc.yol_m[-1]
        else:
            # NE KADAR ILERI: yayin_ufuk_s'e gore (replan_hz'e DEGIL -- bkz.
            # parametre yorumu, canli SITL testinde bulunan bir hatanin
            # duzeltmesi). guvenli_ileri_nokta bu mesafeyi rota UZERINDE,
            # SADECE baslangictan gorus hatti acik kaldigi surece kat eder --
            # rota bir donusten geciyorsa, donusun otesine (engelin arkasina)
            # GECMEZ (bkz. o fonksiyonun docstring'i).
            replan_periyodu_s = 1.0 / max(self.replan_hz, 0.1)
            azami_mesafe_m = self.seyir_hizi_mps * max(self.yayin_ufuk_s, replan_periyodu_s)
            nokta_m = guvenli_ileri_nokta(
                sonuc.yol_m, engeller_m, azami_mesafe_m, sinir_koseleri=sinir_koseleri_m)
        nokta_lat, nokta_lon = _lat_lon_uret(nokta_m[0], nokta_m[1], self.own_lat, self.own_lon)

        if not sonuc.kacis_modu:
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
