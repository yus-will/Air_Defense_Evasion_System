"""HSS (Hava Savunma Sistemi) bolge modeli ve temel geometri.

Bu modul SADECE veri modeli + geometrik yardimci fonksiyonlari icerir.
Bir bolgeye "nasil kacinilacagi" (kacinma algoritmasi) BURADA DEGIL --
o secim henuz yapilmadi (bkz. CLAUDE.md #50). Burada olanlar:

  - bir HSS bolgesini temsil eden veri yapisi
  - "bu nokta bolgenin icinde mi" sorusuna cevap
  - "bu dogru parcasi bolgeyi kesiyor mu" sorusuna cevap
  - bolgeye olan en yakin mesafe

Bunlar herhangi bir kacinma stratejisinin (teget etrafindan dolanma,
potansiyel alan, replanlama...) ustune kurulacagi ORTAK zemin.

Koordinatlar: lat/lon (WGS84 derece) + yerel duzlem projeksiyonu icin
takip_ws/uav_takip_node.py ile AYNI basit equirectangular yaklasim
kullanilir (kucuk alanlarda, kutuplardan uzakta yeterince dogru).
"""

import json
import math
import os
from dataclasses import dataclass, field

EARTH_RADIUS_M = 6371000.0


def bolge_dosyasi_yaz(yol, veri):
    """hss_bolgeleri.json'i ATOMIK yazar (once .tmp, sonra os.replace).

    NEDEN ATOMIK: hss_kacinma_node artik bu dosyayi CALISIRKEN periyodik
    olarak yeniden okuyor. Duz `open(yol, 'w')` dosyayi ONCE sifirlayip
    sonra doldurur; o iki islem arasinda okuyan bir surec BOS ya da YARIM
    bir JSON gorur. Kacinma dugumu icin bunun anlami "hic bolge yok"tur --
    yani ucak, kaydet tusuna basildigi anda bir kac yuz milisaniye boyunca
    tehdit bolgelerini gormezden gelebilir. Kabul edilemez.

    os.replace() POSIX'te AYNI dosya sistemi icinde atomiktir: okuyucu ya
    tamamen eski ya da tamamen yeni dosyayi gorur, arada bir hal yoktur.
    Bu yuzden gecici dosya kasten hedefle AYNI dizinde olusturuluyor.

    flush + fsync: replace'ten once verinin gercekten diske inmesi icin;
    aksi halde ani bir guc kesintisinde isim yeni, icerik bos kalabilir."""
    dizin = os.path.dirname(yol) or '.'
    os.makedirs(dizin, exist_ok=True)
    gecici = os.path.join(dizin, f'.{os.path.basename(yol)}.tmp')
    try:
        with open(gecici, 'w') as f:
            json.dump(veri, f, indent=2, ensure_ascii=False)
            f.write('\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(gecici, yol)
    except BaseException:
        # Yarim kalan gecici dosyayi birakma; asil hatayi da yutma.
        try:
            os.unlink(gecici)
        except OSError:
            pass
        raise


def _yerel_metre(lat, lon, lat0, lon0):
    """(lat, lon) noktasini (lat0, lon0) merkezli yerel duzlemde (dogu, kuzey)
    metreye cevirir. uav_takip_node.py'deki KF origin donusumuyle aynidir --
    tutarlilik icin ayni yontem tercih edildi."""
    e = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    n = math.radians(lat - lat0) * EARTH_RADIUS_M
    return e, n


def _lat_lon_uret(e, n, lat0, lon0):
    """_yerel_metre'nin TERSI: (lat0,lon0) merkezli yerel duzlemdeki (e,n)
    metre noktasini geri (lat,lon) dereceye cevirir. hss_theta_star'in ürettigi
    rota noktalarini (yerel metre) tekrar NavSatFix olarak yayinlamak icin
    gerekli -- kacinma dugumunde kullanilir."""
    lat = lat0 + math.degrees(n / EARTH_RADIUS_M)
    lon = lon0 + math.degrees(e / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
    return lat, lon


@dataclass
class HssBolgesi:
    """Dairesel bir HSS tehdit/yasak bolgesi.

    Yarisma kurallarina gore bolgeler MAC/koordinat listesiyle poligon da
    olabilir -- ilk surum kasitli olarak sadece daireyi destekliyor (en
    yaygin/basit temsil). Poligon ihtiyaci netlesirse ayri bir tip eklenir,
    bu siniftan degil.
    """

    isim: str
    merkez_lat: float
    merkez_lon: float
    yaricap_m: float
    # Yarismada bolgeler ANLIK olarak aktive/deaktive edilebiliyor --
    # bu yuzden sabit bir varsayim degil, calisma zamaninda degisen bir alan.
    aktif: bool = True
    # Guvenlik payi: yaricapa ekstra eklenip "kacinilacak" sinir buyutulebilir
    # (GPS hatasi, ucagin donus yaricapi vs. icin). Ayri tutuluyor ki ham
    # yaricap (yarismanin verdigi deger) ile pay birbirine karismasin.
    guvenlik_payi_m: float = 0.0

    @property
    def efektif_yaricap_m(self):
        return self.yaricap_m + self.guvenlik_payi_m

    def nokta_mesafesi_m(self, lat, lon):
        """Bolge MERKEZINE olan mesafe (metre). Ucagin bolge disinda ne kadar
        oldugunu anlamak icin `nokta_mesafesi_m(...) - efektif_yaricap_m` kullan."""
        e, n = _yerel_metre(lat, lon, self.merkez_lat, self.merkez_lon)
        return math.hypot(e, n)

    def icinde_mi(self, lat, lon):
        if not self.aktif:
            return False
        return self.nokta_mesafesi_m(lat, lon) <= self.efektif_yaricap_m

    def dogru_parcasi_kesisir_mi(self, lat1, lon1, lat2, lon2):
        """(lat1,lon1)-(lat2,lon2) dogru parcasi bu bolgeyi kesiyor mu?

        Nokta-dogru en yakin mesafe testi: yerel duzleme projekte edip
        parametrik dogru uzerinde merkeze en yakin noktayi (t sinirlanmis
        [0,1]) bulur, o noktanin merkeze mesafesini efektif yaricapla
        karsilastirir.
        """
        if not self.aktif:
            return False
        e1, n1 = _yerel_metre(lat1, lon1, self.merkez_lat, self.merkez_lon)
        e2, n2 = _yerel_metre(lat2, lon2, self.merkez_lat, self.merkez_lon)
        de, dn = e2 - e1, n2 - n1
        uzunluk_kare = de * de + dn * dn
        if uzunluk_kare < 1e-9:
            return math.hypot(e1, n1) <= self.efektif_yaricap_m
        t = -(e1 * de + n1 * dn) / uzunluk_kare
        t = max(0.0, min(1.0, t))
        en_yakin_e = e1 + t * de
        en_yakin_n = n1 + t * dn
        return math.hypot(en_yakin_e, en_yakin_n) <= self.efektif_yaricap_m


@dataclass
class HssDurumu:
    """Bir anlik degerlendirmenin sonucu: hangi bolge(ler) ihlal/risk
    olusturuyor. Kacinma dugumu bunu hesaplar, UI koprusu bunu disariya
    aktarir -- iki dugum arasindaki ORTAK sozlesme budur."""

    ihlal_edilen: list = field(default_factory=list)   # icindeyiz
    risk_altinda: list = field(default_factory=list)    # rota kesisiyor ama henuz icinde degiliz
    en_yakin_mesafe_m: float = float('inf')
    # Yarisma alani siniri tanimliysa VE ucak onun disindaysa True. HSS
    # bolgelerinden BAGIMSIZ bir alan -- "guvensiz" olmanin ikinci turu
    # (bkz. hss_theta_star._nokta_guvensiz_mi ile ayni ayrim).
    alan_disinda: bool = False

    @property
    def guvenli_mi(self):
        return not self.ihlal_edilen and not self.risk_altinda and not self.alan_disinda
