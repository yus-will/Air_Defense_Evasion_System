"""Yarisma alani siniri -- dugum seviyesinde testler.

Kullanicinin sorusu ("kaçınmayı da alan sınırına göre çalıştıralım mı,
öbür türlü çok büyük bi işlem gücü ister sanki") uzerine eklendi. Saf
Python tarafi (theta_star_rota + sinir_koseleri, poligon geometrisi)
test_hss_theta_star.py'de kapsamli test edildi -- burada SADECE
HssKacinmaNode'un dosya yukleme/canli yeniden yukleme/durum hesaplama
katmaninin dogru bagli oldugunu kanitliyoruz (ayni desen,
test_bolge_yeniden_yukleme.py ile).

Neyi kanitlamaya calisiyor:
  1. `alan_dosyadan_yukle` hatalari yutmuyor (HSS bolge yukleyicisiyle
     AYNI felsefe).
  2. Dugum alan dosyasini calisirken izliyor, yeni sinir KENDILIGINDEN
     aliniyor.
  3. Dosya bozulursa ESKI sinir KORUNUYOR (dosya hatasi asla kisidi
     kapatmaz -- HSS bolgeleriyle AYNI guvenlik ilkesi).
  4. `_mevcut_durumu_hesapla` ucak alanin disina ciktiginda
     `alan_disinda=True` ve `guvenli_mi=False` uretiyor.
"""

import os

import pytest
import rclpy
from rclpy.parameter import Parameter

from hss_kacinma.hss_bolge import bolge_dosyasi_yaz
from hss_kacinma.hss_kacinma_node import HssKacinmaNode, alan_dosyadan_yukle


def _alan_verisi(*koseler):
    return {'koseler': [{'lat': lat, 'lon': lon} for (lat, lon) in koseler]}


# Basit ~100m x 100m kare alan (yaklasik -35.363,149.165 civarinda,
# equirectangular yaklasiklikla).
_KARE_KOSELER = [
    (-35.3635, 149.1645),
    (-35.3635, 149.1655),
    (-35.3625, 149.1655),
    (-35.3625, 149.1645),
]
_MERKEZ = (-35.363, 149.165)
_UZAKTA = (-35.360, 149.165)  # alanin belirgin sekilde disinda


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _dugum(ros_ctx, bolgeler_yolu, alan_yolu):
    del ros_ctx
    return HssKacinmaNode(parameter_overrides=[
        Parameter('bolgeler_dosyasi', Parameter.Type.STRING, bolgeler_yolu),
        Parameter('alan_dosyasi', Parameter.Type.STRING, alan_yolu),
        Parameter('bolge_yenileme_hz', Parameter.Type.DOUBLE, 0.0),
        Parameter('own_navsat_topic', Parameter.Type.STRING, 'test/navsat'),
    ])


def _mtime_ilerlet(yol):
    st = os.stat(yol)
    os.utime(yol, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000_000))


# ---------- 1. yukleyici hatalari yutmuyor ----------

def test_bozuk_alan_dosyasi_exception_firlatir(tmp_path):
    yol = tmp_path / 'bozuk.json'
    yol.write_text('{"koseler": [')
    with pytest.raises(ValueError):
        alan_dosyadan_yukle(str(yol))


def test_eksik_alan_exception_firlatir(tmp_path):
    yol = tmp_path / 'eksik.json'
    yol.write_text('{"koseler": [{"lat": 1.0}]}')
    with pytest.raises(KeyError):
        alan_dosyadan_yukle(str(yol))


def test_gecerli_alan_dogru_yuklenir(tmp_path):
    yol = tmp_path / 'alan.json'
    bolge_dosyasi_yaz(str(yol), _alan_verisi(*_KARE_KOSELER))
    koseler = alan_dosyadan_yukle(str(yol))
    assert koseler == _KARE_KOSELER


# ---------- 2-3. dugum: canli yeniden yukleme + hata durumunda koruma ----------

def test_alan_yeniden_baslatmadan_alinir(ros, tmp_path):
    bolgeler_yol = str(tmp_path / 'bolgeler.json')
    alan_yol = str(tmp_path / 'alan.json')
    bolge_dosyasi_yaz(bolgeler_yol, {'bolgeler': []})
    dugum = _dugum(ros, bolgeler_yol, alan_yol)
    try:
        assert dugum.alan_koseleri == []

        bolge_dosyasi_yaz(alan_yol, _alan_verisi(*_KARE_KOSELER))
        assert dugum._alani_tazele() is True
        assert dugum.alan_koseleri == _KARE_KOSELER
    finally:
        dugum.destroy_node()


def test_bozuk_alan_dosyasi_eski_siniri_korur(ros, tmp_path):
    bolgeler_yol = str(tmp_path / 'bolgeler.json')
    alan_yol = str(tmp_path / 'alan.json')
    bolge_dosyasi_yaz(bolgeler_yol, {'bolgeler': []})
    bolge_dosyasi_yaz(alan_yol, _alan_verisi(*_KARE_KOSELER))
    dugum = _dugum(ros, bolgeler_yol, alan_yol)
    try:
        onceki = list(dugum.alan_koseleri)
        assert len(onceki) == 4

        with open(alan_yol, 'w') as f:
            f.write('{ bu json degil')
        _mtime_ilerlet(alan_yol)

        assert dugum._alani_tazele() is False
        assert dugum.alan_koseleri == onceki, 'bozuk dosya siniri sildi!'
    finally:
        dugum.destroy_node()


def test_silinen_alan_dosyasi_eski_siniri_korur(ros, tmp_path):
    bolgeler_yol = str(tmp_path / 'bolgeler.json')
    alan_yol = str(tmp_path / 'alan.json')
    bolge_dosyasi_yaz(bolgeler_yol, {'bolgeler': []})
    bolge_dosyasi_yaz(alan_yol, _alan_verisi(*_KARE_KOSELER))
    dugum = _dugum(ros, bolgeler_yol, alan_yol)
    try:
        onceki = list(dugum.alan_koseleri)
        os.unlink(alan_yol)
        assert dugum._alani_tazele() is False
        assert dugum.alan_koseleri == onceki, 'dosya silinince sinir ucdu!'
    finally:
        dugum.destroy_node()


# ---------- 4. durum hesabi: alan disina cikma ----------

def test_alan_icindeyken_guvenli(ros, tmp_path):
    bolgeler_yol = str(tmp_path / 'bolgeler.json')
    alan_yol = str(tmp_path / 'alan.json')
    bolge_dosyasi_yaz(bolgeler_yol, {'bolgeler': []})
    bolge_dosyasi_yaz(alan_yol, _alan_verisi(*_KARE_KOSELER))
    dugum = _dugum(ros, bolgeler_yol, alan_yol)
    try:
        dugum.own_lat, dugum.own_lon = _MERKEZ
        durum = dugum._mevcut_durumu_hesapla()
        assert durum.alan_disinda is False
        assert durum.guvenli_mi is True
    finally:
        dugum.destroy_node()


def test_alan_disina_ciktiginda_guvensiz_bildirilir(ros, tmp_path):
    bolgeler_yol = str(tmp_path / 'bolgeler.json')
    alan_yol = str(tmp_path / 'alan.json')
    bolge_dosyasi_yaz(bolgeler_yol, {'bolgeler': []})
    bolge_dosyasi_yaz(alan_yol, _alan_verisi(*_KARE_KOSELER))
    dugum = _dugum(ros, bolgeler_yol, alan_yol)
    try:
        dugum.own_lat, dugum.own_lon = _UZAKTA
        durum = dugum._mevcut_durumu_hesapla()
        assert durum.alan_disinda is True
        assert durum.guvenli_mi is False
    finally:
        dugum.destroy_node()


def test_alan_tanimsizsa_hicbir_kisit_yok(ros, tmp_path):
    """Alan dosyasi hic verilmemis/bos -- eski davranis (kisit yok)
    korunmali, kimse yanlislikla 'her yer disarida' sanmamali."""
    bolgeler_yol = str(tmp_path / 'bolgeler.json')
    bolge_dosyasi_yaz(bolgeler_yol, {'bolgeler': []})
    dugum = _dugum(ros, bolgeler_yol, '')
    try:
        dugum.own_lat, dugum.own_lon = _UZAKTA
        durum = dugum._mevcut_durumu_hesapla()
        assert durum.alan_disinda is False
        assert durum.guvenli_mi is True
    finally:
        dugum.destroy_node()
