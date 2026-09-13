"""HSS bolge dosyasinin CALISIRKEN yeniden yuklenmesi icin testler.

Neyi kanitlamaya calisiyor (CLAUDE.md #29: "calisti" yeterli degil):

  1. Yazim gercekten atomik -- okuyucu yarim dosya goremez, gecici dosya
     ortalikta kalmaz.
  2. Bozuk/eksik veri SESSIZCE bos listeye donusmuyor, exception firlatiyor.
  3. Dugum dosya degisince yeni bolgeleri KENDILIGINDEN aliyor.
  4. Dosya bozulunca/silinince ESKI bolgeler KORUNUYOR -- bir dosya hatasi
     asla kacinmayi kapatmamali. Bu, ozelligin en kritik davranisi.
  5. Bolge seti degisince histerezis referansi sifirlaniyor; icerik ayni
     kalarak dosyaya sadece dokunulduysa sifirlanmiyor.

3-5 gercek bir rclpy Node uzerinde calisir ama timer beklemez:
`_bolgeleri_tazele()` dogrudan cagrilir -- ayni kod yolu, deterministik
sure. Timer'in kendisi rclpy'nin isi, onu test etmiyoruz.
"""

import json
import math
import os

import pytest
import rclpy
from rclpy.parameter import Parameter

from hss_kacinma.hss_bolge import HssBolgesi, bolge_dosyasi_yaz
from hss_kacinma.hss_kacinma_node import HssKacinmaNode, bolgeleri_dosyadan_yukle


def _veri(*bolgeler):
    return {'bolgeler': list(bolgeler)}


def _b(isim='hss1', lat=-35.363, lon=149.165, yaricap=80.0, aktif=True):
    return {
        'isim': isim, 'merkez_lat': lat, 'merkez_lon': lon,
        'yaricap_m': yaricap, 'aktif': aktif,
    }


# ---------- 1. atomik yazim ----------

def test_atomik_yazim_gecici_dosya_birakmaz(tmp_path):
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b()))

    kalanlar = [p.name for p in tmp_path.iterdir()]
    assert kalanlar == ['hss_bolgeleri.json'], f'gecici dosya sizdi: {kalanlar}'
    assert json.loads(open(yol).read())['bolgeler'][0]['isim'] == 'hss1'


def test_atomik_yazim_eski_dosyayi_bozmaz(tmp_path, monkeypatch):
    """Yazim ortasinda hata olursa hedef dosya ESKI halinde kalmali.

    os.replace'ten hemen once patlatiyoruz: atomik desende bu, hedefe hic
    dokunulmamis olmasi demek. Duz open(yol,'w') deseninde ayni senaryo
    dosyayi BOS birakirdi -- kacinma dugumu icin 'hic bolge yok'."""
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b('eski')))

    def patla(*_a, **_k):
        raise OSError('disk doldu (simulasyon)')

    monkeypatch.setattr(os, 'replace', patla)
    with pytest.raises(OSError):
        bolge_dosyasi_yaz(yol, _veri(_b('yeni')))

    assert json.loads(open(yol).read())['bolgeler'][0]['isim'] == 'eski'
    assert [p.name for p in tmp_path.iterdir()] == ['hss_bolgeleri.json']


# ---------- 2. yukleyici hatalari yutmuyor ----------

def test_bozuk_json_exception_firlatir(tmp_path):
    yol = tmp_path / 'bozuk.json'
    yol.write_text('{"bolgeler": [')
    with pytest.raises(ValueError):
        bolgeleri_dosyadan_yukle(str(yol))


def test_eksik_alan_exception_firlatir(tmp_path):
    yol = tmp_path / 'eksik.json'
    yol.write_text(json.dumps({'bolgeler': [{'isim': 'x', 'merkez_lat': 1.0}]}))
    with pytest.raises(KeyError):
        bolgeleri_dosyadan_yukle(str(yol))


def test_nan_yaricap_exception_firlatir(tmp_path):
    """NaN bir yaricap Theta*'i SESSIZCE bozar (karsilastirmalar hep False).

    Planlayiciya hic girmemeli."""
    yol = tmp_path / 'nan.json'
    yol.write_text('{"bolgeler": [{"isim": "x", "merkez_lat": 0.0, '
                   '"merkez_lon": 0.0, "yaricap_m": NaN}]}')
    with pytest.raises(ValueError):
        bolgeleri_dosyadan_yukle(str(yol))


def test_negatif_yaricap_exception_firlatir(tmp_path):
    yol = tmp_path / 'neg.json'
    yol.write_text(json.dumps(_veri(_b(yaricap=-5.0))))
    with pytest.raises(ValueError):
        bolgeleri_dosyadan_yukle(str(yol))


# ---------- 3-5. dugum davranisi ----------

@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _dugum(ros_ctx, yol):
    """Timer'siz (bolge_yenileme_hz=0) dugum: tazelemeyi biz tetikleriz."""
    del ros_ctx  # sadece fixture sirasi icin
    return HssKacinmaNode(parameter_overrides=[
        Parameter('bolgeler_dosyasi', Parameter.Type.STRING, yol),
        Parameter('bolge_yenileme_hz', Parameter.Type.DOUBLE, 0.0),
    ])


def _mtime_ilerlet(yol):
    """Dosya imzasinin KESIN degismesini garanti et.

    Test icinde iki yazim arasindaki sure cok kisa; ayrica ayni icerik
    yazildiginda boyut da ayni kalir. mtime'i elle ileri alarak 'dosyaya
    dokunuldu' durumunu deterministik uretiyoruz."""
    st = os.stat(yol)
    os.utime(yol, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000_000))


def test_yeni_bolge_yeniden_baslatmadan_alinir(ros, tmp_path):
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b('hss1')))
    dugum = _dugum(ros, yol)
    try:
        assert [b.isim for b in dugum.bolgeler] == ['hss1']

        bolge_dosyasi_yaz(yol, _veri(_b('hss1'), _b('hss2', lat=-35.37)))
        _mtime_ilerlet(yol)

        assert dugum._bolgeleri_tazele() is True
        assert [b.isim for b in dugum.bolgeler] == ['hss1', 'hss2']
    finally:
        dugum.destroy_node()


def test_bozuk_dosya_mevcut_bolgeleri_KORUR(ros, tmp_path):
    """En kritik test: bir dosya hatasi kacinmayi kapatmamali."""
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b('hss1'), _b('hss2', lat=-35.37)))
    dugum = _dugum(ros, yol)
    try:
        onceki = list(dugum.bolgeler)
        assert len(onceki) == 2

        with open(yol, 'w') as f:
            f.write('{ bu json degil')
        _mtime_ilerlet(yol)

        assert dugum._bolgeleri_tazele() is False
        assert dugum.bolgeler == onceki, 'bozuk dosya bolgeleri sildi!'

        # Dosya duzelince imza guncellenmedigi icin YENIDEN denenmeli.
        bolge_dosyasi_yaz(yol, _veri(_b('hss3')))
        _mtime_ilerlet(yol)
        assert dugum._bolgeleri_tazele() is True
        assert [b.isim for b in dugum.bolgeler] == ['hss3']
    finally:
        dugum.destroy_node()


def test_silinen_dosya_mevcut_bolgeleri_KORUR(ros, tmp_path):
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b('hss1')))
    dugum = _dugum(ros, yol)
    try:
        onceki = list(dugum.bolgeler)
        os.unlink(yol)
        assert dugum._bolgeleri_tazele() is False
        assert dugum.bolgeler == onceki, 'dosya silinince bolgeler ucdu!'
    finally:
        dugum.destroy_node()


def test_aktiflik_degisikligi_aninda_yansir(ros, tmp_path):
    """Yarismadaki en sik islem: bir HSS'nin anlik aktif/pasif edilmesi."""
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b('hss1', aktif=True)))
    dugum = _dugum(ros, yol)
    try:
        assert dugum.bolgeler[0].aktif is True
        bolge_dosyasi_yaz(yol, _veri(_b('hss1', aktif=False)))
        _mtime_ilerlet(yol)
        assert dugum._bolgeleri_tazele() is True
        assert dugum.bolgeler[0].aktif is False
    finally:
        dugum.destroy_node()


def test_degisiklikte_histerezis_sifirlanir(ros, tmp_path):
    """Onceki rota ESKI engel setine gore hesaplanmisti; yeni set altinda
    onu 'tercih edilen taraf' saymak yanlis yone ceker."""
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b('hss1')))
    dugum = _dugum(ros, yol)
    try:
        dugum._onceki_yol_lat_lon = [(-35.36, 149.16), (-35.35, 149.17)]
        bolge_dosyasi_yaz(yol, _veri(_b('hss1'), _b('hss2', lat=-35.37)))
        _mtime_ilerlet(yol)
        dugum._bolgeleri_tazele()
        assert dugum._onceki_yol_lat_lon is None
    finally:
        dugum.destroy_node()


def test_ayni_icerik_histerezisi_sifirlamaz(ros, tmp_path):
    """Dosyaya dokunuldu ama bolge seti AYNI -- kararliligi bosuna bozma."""
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, _veri(_b('hss1')))
    dugum = _dugum(ros, yol)
    try:
        referans = [(-35.36, 149.16), (-35.35, 149.17)]
        dugum._onceki_yol_lat_lon = list(referans)
        bolge_dosyasi_yaz(yol, _veri(_b('hss1')))  # birebir ayni icerik
        _mtime_ilerlet(yol)
        assert dugum._bolgeleri_tazele() is False
        assert dugum._onceki_yol_lat_lon == referans
    finally:
        dugum.destroy_node()


def test_olmayan_dosya_ile_baslamak_cokmez(ros, tmp_path):
    """Dosya sonradan olusturulabilir; dugum onu yakalamali."""
    yol = str(tmp_path / 'henuz-yok.json')
    dugum = _dugum(ros, yol)
    try:
        assert dugum.bolgeler == []
        bolge_dosyasi_yaz(yol, _veri(_b('sonradan')))
        assert dugum._bolgeleri_tazele() is True
        assert [b.isim for b in dugum.bolgeler] == ['sonradan']
    finally:
        dugum.destroy_node()


def test_yuklenen_bolge_geometrisi_dogru(tmp_path):
    """Yeniden yukleme sadece isim tasimiyor; geometri de dogru gelmeli."""
    yol = str(tmp_path / 'hss_bolgeleri.json')
    bolge_dosyasi_yaz(yol, {'bolgeler': [{
        'isim': 'merkez', 'merkez_lat': 0.0, 'merkez_lon': 0.0,
        'yaricap_m': 100.0, 'guvenlik_payi_m': 25.0,
    }]})
    (bolge,) = bolgeleri_dosyadan_yukle(yol)
    assert bolge == HssBolgesi('merkez', 0.0, 0.0, 100.0, True, 25.0)
    assert math.isclose(bolge.efektif_yaricap_m, 125.0)
    assert bolge.icinde_mi(0.0, 0.0) is True
