"""hss_theta_star icin birim testler.

Bu modul saf Python oldugu icin (ROS'a bagimli degil) dogrudan pytest ile
calisir -- CLAUDE.md #27 (test hiyerarsisi: en ucuz/hizli test once).
"""

import math

from hss_kacinma.hss_theta_star import (
    _erisilebilir_hedefe_projekte_et,
    _poligon_sinirina_projekte_et,
    guvenli_ileri_nokta,
    nokta_poligon_icinde_mi,
    theta_star_rota,
    yol_uzunlugu_m,
    yolda_nokta,
)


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


def test_baslangic_engelin_icindeyse_cikisa_yonlendirir():
    """Ucagin SU ANKI konumu bir HSS bolgesinin icindeyse (takip gecikmesi,
    gec aktivasyon, ya da onceki bir kacinma hatasi) artik PES EDILMIYOR --
    gorev hedefi birakilip bolgeden CIKISA rota cikariliyor (kacis_modu)."""
    baslangic, hedef = (0.0, 0.0), (0.0, 200.0)
    engel = (0.0, 0.0, 50.0)  # baslangicin tam ustunde, genis yaricap
    sonuc = theta_star_rota(baslangic, hedef, engeller=[engel], hucre_m=10.0)

    assert sonuc.yol_m is not None
    assert sonuc.kacis_modu is True
    cikis = sonuc.yol_m[-1]
    assert math.hypot(*cikis) > engel[2], 'cikis noktasi hala bolgenin icinde!'


def test_projeksiyon_ic_ice_engellerde_sonlu_adimda_biter():
    """`_erisilebilir_hedefe_projekte_et` sinirli (azami_deneme) sayida
    adimla calisir -- ic ice/ust uste binen COK sayida engelde bile
    SONSUZ DONGUYE girmemeli, sonlu bir nokta dondurmeli (fiziksel olarak
    guvenli olsun ya da olmasin -- cagiran taraf zaten sonucu tekrar
    bloklu() ile kontrol ediyor, bkz. theta_star_rota)."""
    # Ic ice, kaydirilmis 6 genis engel -- gercekci "tamamen kusatilmis"a
    # en yakin senaryo.
    engeller = [(i * 40.0, 0.0, 150.0) for i in range(6)]
    nokta = _erisilebilir_hedefe_projekte_et((0.0, 0.0), engeller, azami_deneme=8)
    assert math.isfinite(nokta[0]) and math.isfinite(nokta[1])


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


# ---------- hedef bir HSS bolgesinin icindeyse (canli SITL'de bulunan hata) ----------
#
# Takip modunda hedef ("yuva" noktasi) HSS'den HABERSIZ hesaplaniyor ve
# bolgenin tam uzerine dusebiliyor. Eskiden bu durumda theta_star_rota
# None donuyordu -- consumer (uav_takip_node) bayatlama sonrasi HAM hedefe
# geri donup TAM DA kacinilmasi gereken noktaya ucuyordu (canli SITL
# testinde GERCEKTEN gozlemlendi, bkz. git log). Asagidaki testler bunun
# yerine hedefin en yakin guvenli sinira projekte edildigini kanitlıyor.

def test_hedef_engelin_icindeyse_yine_de_rota_bulunur():
    baslangic, hedef = (0.0, 0.0), (100.0, 0.0)
    engel = (100.0, 0.0, 40.0)  # hedefin TAM UZERINDE bir HSS bolgesi
    sonuc = theta_star_rota(baslangic, hedef, engeller=[engel], hucre_m=10.0)

    assert sonuc.yol_m is not None, (
        'hedef engelin icinde diye PES EDILMEMELI -- en yakin guvenli '
        'sinira projekte edilip oraya rota cikarilmali')

    # Rotanın SON noktasi artik orijinal (ulasilamaz) hedef degil, engelin
    # SINIRININ HEMEN DISINDA bir nokta olmali (icinde degil, cok da uzakta
    # degil -- "mumkun oldugunca yakin guvenli nokta" ilkesi).
    son = sonuc.yol_m[-1]
    mesafe_merkeze = math.hypot(son[0] - engel[0], son[1] - engel[1])
    assert mesafe_merkeze > engel[2], 'rota hala engelin icinde bitiyor!'
    # Marj hucre_m ile olcekleniyor (izgara kuantalamasini asmak icin, bkz.
    # theta_star_rota) -- bu testte hucre_m=10, yani ilk deneme pay_m=10
    # kullanir. Ustune biraz daha tolerans birakip "makul yakinlik"
    # kontrolu yapiyoruz, birebir sayi degil.
    assert mesafe_merkeze < engel[2] + 15.0, (
        'rota gereksiz yere engelden cok uzakta bitiyor (asil hedefe '
        'olabildigince yakin durulmali)')


def test_hedef_projeksiyonu_asil_hedefin_yonunu_korur():
    """Projeksiyon RASTGELE bir yone degil, ucagin ASIL gitmek istedigi
    yone (engel merkezinden hedefe dogru) yapilmali -- boylece ucak
    hedefine mumkun oldugunca yakin, en MANTIKLI noktada bekler."""
    engel = (0.0, 0.0, 50.0)
    hedef = (30.0, 0.0)  # engelin icinde, +e yonunde
    projekte = _erisilebilir_hedefe_projekte_et(hedef, engeller=[engel])
    assert projekte[0] > 50.0  # +e yonunde, sinirin disina cikmis
    assert abs(projekte[1]) < 1e-6  # sadece e ekseninde kalmali (n sapmamali)


def test_hedef_tam_merkezdeyse_tutarli_bir_yon_secer():
    """Hedef TAM engelin merkezindeyse yon matematiksel olarak belirsizdir
    -- ama HER TURDA AYNI (sabit) yonu secmeli, yoksa turdan tura
    titreme/kararsizlik olusur."""
    engel = (10.0, 20.0, 30.0)
    p1 = _erisilebilir_hedefe_projekte_et((10.0, 20.0), engeller=[engel])
    p2 = _erisilebilir_hedefe_projekte_et((10.0, 20.0), engeller=[engel])
    assert p1 == p2


def test_hedef_zaten_disaridaysa_projeksiyon_dokunmaz():
    engel = (0.0, 0.0, 50.0)
    hedef = (200.0, 0.0)
    assert _erisilebilir_hedefe_projekte_et(hedef, engeller=[engel]) == hedef


def test_canli_sitl_senaryosu_regresyon():
    """Canli SITL testinde GERCEKTEN gozlemlenen sayilarla (kucultulmus)
    regresyon testi: hedef, aktif bir HSS bolgesinin ~46 m icinde (bolgenin
    etkin yaricapi 55 m). Eskiden: yol_m=None -> onerilen hedef
    yayinlanmiyor -> uav_takip_node bayatlama sonrasi HAM hedefe donup
    bolgeye giriyordu. Simdi: rota bulunmali VE onerilen SON nokta
    bolgenin DISINDA olmali."""
    baslangic = (-59.5, 26.9)   # own, bolge merkezine gore yerel metre
    hedef = (-45.9, 3.9)         # ham hedef -- bolgenin 46m icinde
    engel = (0.0, 0.0, 55.0)     # HSS bolgesi (yaricap 40 + pay 15)

    assert math.hypot(*hedef) < engel[2], 'test kurulumu hatali: hedef zaten disarida'

    sonuc = theta_star_rota(baslangic, hedef, engeller=[engel], hucre_m=15.0, pay_hucre=3)
    assert sonuc.yol_m is not None
    son = sonuc.yol_m[-1]
    assert math.hypot(*son) > engel[2], (
        'onerilen SON nokta hala bolgenin icinde -- ucak bolgeye girmeye devam eder')


# ---------- guvenli_ileri_nokta: "kose arkasina gecme" hatasinin duzeltmesi ----------
#
# Canli SITL testinde bulunan IKINCI hata: `yolda_nokta` sadece rota
# UZUNLUGUNE gore nokta seciyordu. Rota bir engelin etrafindan donuyorsa,
# yeterince ileri gidildiginde donusun OTESINE (engelin ARKASINA) duson bir
# nokta secilebiliyordu -- o nokta tek basina guvenli olsa da, ucagin SU
# ANKI konumundan oraya DUZ CIZGIYLE gitmesi (ArduPilot GUIDED modun
# yaptigi tam olarak budur) engelin ORTASINDAN geciyordu.

def test_guvenli_ileri_nokta_koseyi_asmaz():
    # L-seklinde bir rota: baslangictan (50,0)'a, oradan (50,50)'ye.
    # Engel tam (25,25)'te -- baslangictan (50,50)'ye DOGRUDAN cizilen
    # cizgi engelin icinden gecer, ama (50,0) uzerinden giden KOSELI
    # rota gecmez.
    yol = [(0.0, 0.0), (50.0, 0.0), (50.0, 50.0)]
    engel = (25.0, 25.0, 20.0)

    # Once dogrula: DUZ CIZGI (0,0)->(50,50) GERCEKTEN engelden geciyor mu?
    duz_cizgi_mesafe = _nokta_dogru_mesafesi_test_yardimci(engel, (0.0, 0.0), (50.0, 50.0))
    assert duz_cizgi_mesafe < engel[2], 'test kurulumu hatali: duz cizgi zaten guvenli'

    # azami_mesafe_m rotanin TAMAMINI (100m) kapsayacak kadar buyuk --
    # eskiden bu, dogrudan (50,50)'yi (kosenin OTESI) dondururdu.
    nokta = guvenli_ileri_nokta(yol, engeller=[engel], azami_mesafe_m=200.0)

    # Donen nokta, BASLANGICTAN duz cizgiyle gidildiginde GUVENLI olmali.
    mesafe = _nokta_dogru_mesafesi_test_yardimci(engel, yol[0], nokta)
    assert mesafe > engel[2], (
        f'guvenli_ileri_nokta koseyi asip engelin arkasina gecti: {nokta}')
    # Ayrica GERCEKTEN ilerlemis olmali (baslangicta kalmamis) -- ilk
    # segment (0,0)->(50,0) engelden yeterince uzak, oraya kadar
    # ilerleyebilmeli.
    assert nokta[0] > 30.0, 'gereksiz yere az ilerledi'


def test_guvenli_ileri_nokta_engelsiz_yolda_yolda_nokta_ile_ayni():
    yol = [(0.0, 0.0), (100.0, 0.0)]
    nokta = guvenli_ileri_nokta(yol, engeller=[], azami_mesafe_m=40.0)
    assert math.isclose(nokta[0], 40.0, abs_tol=2.0)
    assert abs(nokta[1]) < 1e-6


def test_guvenli_sinir_disi_baslangic_yanlislikla_kacis_tetiklemez():
    """Canli SITL testinde bulunan UCUNCU (ve en sinsi) hata: ucagin SU
    ANKI konumu bolgenin ACIKCA disinda (58.6m, efektif yaricap 55m)
    olmasina ragmen, grid kuantalamasi (15m hucre) onu YANLISLIKLA
    "engelin icinde" siniflandirip GEREKSIZ bir kacis modu / kusatilmis
    alarmi tetikliyordu. Blokluluk artik SUREKLI geometriyle (grid
    kuantalamasindan bagimsiz) kontrol ediliyor -- bu asla olmamali."""
    baslangic = (0.0, 0.0)  # own konum (her zaman yerel orijin)
    hedef = (51.80355509624868, 29.13307078079859)  # canli testte GERCEKTEN gozlemlenen ham hedef
    engel = (53.61804038913756, 23.57332444838609, 55.0)  # ayni HSS bolgesi

    baslangic_mesafe = math.hypot(baslangic[0] - engel[0], baslangic[1] - engel[1])
    assert baslangic_mesafe > engel[2], 'test kurulumu hatali: baslangic zaten icerde'

    sonuc = theta_star_rota(baslangic, hedef, engeller=[engel], hucre_m=15.0, pay_hucre=3)
    assert sonuc.yol_m is not None, (
        'GUVENLI bir baslangictan (bolgenin 58.6m disinda) rota bulunamamasi '
        'grid kuantalama hatasidir -- kacis_modu YANLISLIKLA tetiklenmis olabilir')
    assert sonuc.kacis_modu is False, (
        'ucak zaten guvenliyken kacis moduna girdi -- gereksiz/yanlis alarm')


def test_guvenli_ileri_nokta_azami_mesafeyi_asmaz():
    yol = [(0.0, 0.0), (100.0, 0.0)]
    nokta = guvenli_ileri_nokta(yol, engeller=[], azami_mesafe_m=1000.0)
    # Yol uzunlugunu (100m) asmamali.
    assert nokta[0] <= 100.0 + 1e-6


# ---------- yarisma alani siniri (poligon kisiti) ----------
#
# Kullanicinin sorusu ("kaçınmayı da alan sınırına göre çalıştıralım mı")
# uzerine eklendi: alanin DISI, HSS bolgeleriyle AYNI Theta* aramasina,
# AYNI maliyetle "engel" olarak dahil edildi (ayri bir katman degil).

# Basit 100x100'luk kare alan, (0,0)-(100,0)-(100,100)-(0,100).
_KARE_ALAN = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]


def testnokta_poligon_icinde_mi_temel():
    assert nokta_poligon_icinde_mi((50.0, 50.0), _KARE_ALAN) is True
    assert nokta_poligon_icinde_mi((150.0, 50.0), _KARE_ALAN) is False
    assert nokta_poligon_icinde_mi((-10.0, 50.0), _KARE_ALAN) is False


def test_poligon_sinirina_projekte_et_iceri_iter():
    disarida = (150.0, 50.0)  # sag kenarin 50m disinda
    icerde = _poligon_sinirina_projekte_et(disarida, _KARE_ALAN, pay_m=5.0)
    assert nokta_poligon_icinde_mi(icerde, _KARE_ALAN) is True
    # En yakin kenara (x=100) projekte edilip merkeze (50,50) dogru 5m
    # itilmis olmali -- yani x koordinati 100'den kucuk olmali.
    assert icerde[0] < 100.0


def test_hedef_alan_disindaysa_yine_de_rota_bulunur():
    baslangic = (50.0, 50.0)
    hedef = (200.0, 50.0)  # alanin cok disinda
    sonuc = theta_star_rota(baslangic, hedef, engeller=[], sinir_koseleri=_KARE_ALAN, hucre_m=10.0)
    assert sonuc.yol_m is not None
    son = sonuc.yol_m[-1]
    assert nokta_poligon_icinde_mi(son, _KARE_ALAN) is True


def test_baslangic_alan_disindaysa_kacis_moduna_gecer():
    baslangic = (150.0, 50.0)  # alanin disinda
    hedef = (50.0, 50.0)
    sonuc = theta_star_rota(baslangic, hedef, engeller=[], sinir_koseleri=_KARE_ALAN, hucre_m=10.0)
    assert sonuc.yol_m is not None
    assert sonuc.kacis_modu is True
    assert nokta_poligon_icinde_mi(sonuc.yol_m[-1], _KARE_ALAN) is True


def test_rota_alanin_disina_cikmaz():
    """Ikisi de alanin icindeyken bile, ARADAKI rota disariya SAPMAMALI --
    bu, alan sinirinin sadece uc noktalarda degil, A* aramasinin ICINDE
    (bloklu()) de calistigini dogrular."""
    baslangic = (5.0, 50.0)
    hedef = (95.0, 50.0)
    # Alanin SAG UST kösesini keserek disariya cikan dar bir "L" alan --
    # duz cizgi kesinlikle disina tasar.
    dar_alan = [(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (50.0, 60.0),
                (50.0, 100.0), (0.0, 100.0)]
    sonuc = theta_star_rota(baslangic, hedef, engeller=[], sinir_koseleri=dar_alan, hucre_m=5.0)
    assert sonuc.yol_m is not None
    for i in range(1, len(sonuc.yol_m)):
        a, b = sonuc.yol_m[i - 1], sonuc.yol_m[i]
        for t in [k / 20.0 for k in range(21)]:
            p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            assert nokta_poligon_icinde_mi(p, dar_alan), f'rota alan disina cikti: {p}'


def test_guvenli_ileri_nokta_alan_disina_cikmaz():
    """guvenli_ileri_nokta da (sadece theta_star_rota degil) sinira
    saygi gostermeli -- LOS kontrolu engellerle AYNI mantikta calismali."""
    yol = [(50.0, 50.0), (150.0, 50.0)]  # duz cizgi alanin disina cikiyor
    nokta = guvenli_ileri_nokta(yol, engeller=[], azami_mesafe_m=100.0, sinir_koseleri=_KARE_ALAN)
    assert nokta[0] <= 100.0 + 1e-6


def test_sinir_verilmezse_eski_davranis_degismez():
    """Geriye donuk uyumluluk: sinir_koseleri=None (varsayilan) iken hicbir
    davranis degismemeli -- mevcut cagrilar/testler etkilenmemeli."""
    baslangic, hedef = (0.0, 0.0), (200.0, 0.0)
    sonuc = theta_star_rota(baslangic, hedef, engeller=[], hucre_m=10.0)
    assert sonuc.yol_m is not None
    assert sonuc.kacis_modu is False


def _nokta_dogru_mesafesi_test_yardimci(engel, a, b):
    """Test yardimcisi: engel merkezinin (a)-(b) dogru parcasina mesafesi."""
    oe, on, _ = engel
    abx, aby = b[0] - a[0], b[1] - a[1]
    uzunluk_kare = abx * abx + aby * aby
    if uzunluk_kare < 1e-9:
        return math.hypot(oe - a[0], on - a[1])
    t = ((oe - a[0]) * abx + (on - a[1]) * aby) / uzunluk_kare
    t = max(0.0, min(1.0, t))
    return math.hypot(oe - (a[0] + abx * t), on - (a[1] + aby * t))
