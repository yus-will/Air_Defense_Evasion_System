"""hss_theta_star icin birim testler.

Bu modul saf Python oldugu icin (ROS'a bagimli degil) dogrudan pytest ile
calisir -- CLAUDE.md #27 (test hiyerarsisi: en ucuz/hizli test once).
"""

import math

from hss_kacinma.hss_theta_star import theta_star_rota, yol_uzunlugu_m, yolda_nokta


def _mesafe(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def test_engelsizde_duz_cizgiye_yakin():
    baslangic, hedef = (0.0, 0.0), (200.0, 0.0)
    sonuc = theta_star_rota(baslangic, hedef, engeller=[], hucre_m=10.0)
    assert sonuc.yol_m is not None
    uzunluk = yol_uzunlugu_m(sonuc.yol_m)
    duz = _mesafe(baslangic, hedef)
    # Izgara kuantalamasi payi birakiliyor ama sapma kucuk olmali.
    assert uzunluk <= duz * 1.05 + 5.0


def test_tek_engelden_kacinir():
    baslangic, hedef = (0.0, 0.0), (0.0, 200.0)
    engel = (0.0, 100.0, 40.0)  # tam ortada, yaricap 40 m
    sonuc = theta_star_rota(baslangic, hedef, engeller=[engel], hucre_m=10.0)
    assert sonuc.yol_m is not None

    # Rota uzunluğu düz çizgiden UZUN olmalı (gerçekten dolanıyor).
    duz = _mesafe(baslangic, hedef)
    uzunluk = yol_uzunlugu_m(sonuc.yol_m)
    assert uzunluk > duz

    # Rotanın hiçbir segmenti engelin içinden geçmemeli (kaba örnekleme ile
    # kontrol -- her segment üzerinde 20 noktada merkeze mesafe ölçülüyor).
    oe, on, r = engel
    guvenlik_payi = 12.0  # izgara kuantalama toleransı
    for i in range(1, len(sonuc.yol_m)):
        a, b = sonuc.yol_m[i - 1], sonuc.yol_m[i]
        for t in [k / 20.0 for k in range(21)]:
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            assert math.hypot(x - oe, y - on) >= r - guvenlik_payi


def test_histerezis_onceki_saga_yakin_kalir():
    baslangic, hedef = (0.0, 0.0), (0.0, 100.0)
    engel = (0.0, 50.0, 20.0)
    saga_gitmis_rota = [(0.0, 0.0), (35.0, 50.0), (0.0, 100.0)]

    sonuc = theta_star_rota(
        baslangic, hedef, engeller=[engel], hucre_m=8.0,
        onceki_yol_m=saga_gitmis_rota, histerezis_agirligi=3.0)

    assert sonuc.yol_m is not None
    # Sola (negatif e) belirgin bir sapma OLMAMALI -- histerezis onu saga
    # (pozitif e) kilitli tutmali.
    assert all(e > -5.0 for (e, n) in sonuc.yol_m)


def test_histerezis_onceki_sola_yakin_kalir():
    baslangic, hedef = (0.0, 0.0), (0.0, 100.0)
    engel = (0.0, 50.0, 20.0)
    sola_gitmis_rota = [(0.0, 0.0), (-35.0, 50.0), (0.0, 100.0)]

    sonuc = theta_star_rota(
        baslangic, hedef, engeller=[engel], hucre_m=8.0,
        onceki_yol_m=sola_gitmis_rota, histerezis_agirligi=3.0)

    assert sonuc.yol_m is not None
    assert all(e < 5.0 for (e, n) in sonuc.yol_m)
    # Gercekten sola sapmis olmali (sadece duz gitmemis).
    assert min(e for (e, n) in sonuc.yol_m) < -10.0


def test_baslangic_engelin_icindeyse_rota_bulunamaz():
    baslangic, hedef = (0.0, 0.0), (0.0, 200.0)
    engel = (0.0, 0.0, 50.0)  # baslangicin tam ustunde, genis yaricap
    sonuc = theta_star_rota(baslangic, hedef, engeller=[engel], hucre_m=10.0)
    assert sonuc.yol_m is None


def test_baslangic_hedef_ayni_hucredeyse_ikisini_de_korur():
    baslangic, hedef = (100.0, 100.0), (105.0, 102.0)  # ~5.4 m arayla, tek hucreye duser
    sonuc = theta_star_rota(baslangic, hedef, engeller=[], hucre_m=15.0)
    assert sonuc.yol_m == [baslangic, hedef]


def test_yolda_nokta_dogru_uzerinde_dogru_hesaplar():
    yol = [(0.0, 0.0), (10.0, 0.0)]
    assert yolda_nokta(yol, 4.0) == (4.0, 0.0)
    # Yol uzunlugunu asan mesafe -- yolun sonuna kenetlenir.
    assert yolda_nokta(yol, 15.0) == (10.0, 0.0)
    assert yolda_nokta(yol, 0.0) == (0.0, 0.0)
