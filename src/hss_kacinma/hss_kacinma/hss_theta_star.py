"""Theta* tabanli kacinma rotasi + histerezis.

KARAR (kullanici ile konusulup netlesti, bkz. CLAUDE.md #50):
    Kacinma algoritmasi: Theta* (ızgara tabanli, gorus hatti/any-angle).

NEDEN GRID TABANLI THETA* (daire-tegetleri/visibility-graph DEGIL):
    HSS bolgeleri su an dairesel ama ilerde poligon olma ihtimali var
    (hss_bolge.py'deki not). Izgara tabanli yontem bolge SEKLINDEN
    BAGIMSIZ calisir -- sadece `blocked(x,y)` fonksiyonuna bakar. Tam
    tegetlerle (visibility graph) cozum daireler icin daha "temiz" olurdu
    ama sekil degisirse tamamen yeniden yazilmasi gerekirdi. Bu modul,
    onceki oturumda bir demo uygulamasinda GERCEKTEN calistirilip
    dogrulanan (Node.js olmadigi icin Python'da JPS ile capraz kontrol
    edilen) Theta* mantiginin ayni birebir port edilmis halidir.

NEDEN HISTEREZIS:
    Simetrik bir engelde (baslangic-hedef dogrusu engelin TAM ortasindan
    geciyorsa) sagdan/soldan dolanmak matematiksel olarak esit maliyette
    olabilir. Her turda sifirdan planlama yapan bir sistem, kucuk bir
    sayisal yuvarlama farkiyla taraf degistirip ucagi savurabilir --
    bunu onceki oturumdaki interaktif demo'da GERCEKTEN gozlemledik.
    Cozum: aramaya, "bir onceki turun rotasindan ne kadar UZAKTA kaliyor"
    diye kucuk bir ceza ekliyoruz (bkz. `_histerezis_cezasi`). Bu, hicbir
    zaman GUVENLIGI etkilemez -- sadece halihazirda ACIK (guvenli) hucreler
    arasinda tercih degistirir; blocked() kontrolu hala MUTLAK.

Bu modul saf Python'dir, ROS'a hic dokunmaz -- kolayca birim test edilir
(bkz. test/test_hss_theta_star.py).
"""

from dataclasses import dataclass
import math

VARSAYILAN_HUCRE_M = 15.0
VARSAYILAN_PAY_HUCRE = 3
AZAMI_HUCRE_SAYISI = 40000  # bundan buyukse hucre boyutu otomatik kabalastirilir
VARSAYILAN_HISTEREZIS_AGIRLIGI = 0.35


def _uzaklik(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _isaret(v):
    return 1 if v > 0 else (-1 if v < 0 else 0)


@dataclass
class RotaSonucu:
    yol_m: list          # [(e, n), ...] yerel metre -- None ise rota bulunamadi
    incelenen_hucre: int
    hucre_m: float


def _izgara_kur(baslangic, hedef, engeller, hucre_m, pay_hucre):
    """Baslangic + hedef + tum AKTIF engelleri kapsayan en kucuk izgarayi
    kurar. Sabit/genis bir harita yerine HER TUR icin dinamik kurulur --
    boylece ucus alani buyuk olsa da izgara sadece ilgili koridoru kapsar.
    """
    xs = [baslangic[0], hedef[0]]
    ys = [baslangic[1], hedef[1]]
    for (e, n, r) in engeller:
        xs += [e - r, e + r]
        ys += [n - r, n + r]

    min_e, max_e = min(xs) - pay_hucre * hucre_m, max(xs) + pay_hucre * hucre_m
    min_n, max_n = min(ys) - pay_hucre * hucre_m, max(ys) + pay_hucre * hucre_m

    cols = max(2, math.ceil((max_e - min_e) / hucre_m) + 1)
    rows = max(2, math.ceil((max_n - min_n) / hucre_m) + 1)

    # Performans guvenlik agi: engeller cok yayilmissa hucre sayisi patlamasin.
    # (CLAUDE.md #34 -- "acikca zamanlama gereksinimini karsilayamayacak
    # mimarilerden kacin".) Boyle bir durumda hucreyi kabalastirip yeniden
    # dene -- dogruluktan odun verir ama 1 Hz replanlamayi asla kilitlemez.
    while cols * rows > AZAMI_HUCRE_SAYISI:
        hucre_m *= 1.5
        cols = max(2, math.ceil((max_e - min_e) / hucre_m) + 1)
        rows = max(2, math.ceil((max_n - min_n) / hucre_m) + 1)

    return min_e, min_n, cols, rows, hucre_m


def theta_star_rota(baslangic, hedef, engeller,
                     hucre_m=VARSAYILAN_HUCRE_M,
                     pay_hucre=VARSAYILAN_PAY_HUCRE,
                     onceki_yol_m=None,
                     histerezis_agirligi=VARSAYILAN_HISTEREZIS_AGIRLIGI):
    """Baslangictan hedefe, `engeller`den kacinan bir Theta* rotasi hesaplar.

    baslangic, hedef : (e, n) yerel metre (aynı orijine gore)
    engeller          : [(e, n, efektif_yaricap_m), ...] -- SADECE aktif olanlar
    onceki_yol_m      : bir onceki turun rotasi ([(e,n), ...]) ya da None --
                        histerezis referansi (bkz. modul docstring'i)
    histerezis_agirligi: 0 ise histerezis tamamen kapali (metre basi ek maliyet
                        carpani; birimi "maliyet metresi / sapma metresi")

    Doner: RotaSonucu. Rota bulunamazsa `.yol_m` None olur (baslangic/hedef
    bir engelin icinde kalmis olabilir, ya da -- teorik olarak, izgara sonlu
    oldugu icin pratikte olmaz -- tamamen kusatilmis olabilir).
    """
    min_e, min_n, cols, rows, hucre_m = _izgara_kur(baslangic, hedef, engeller, hucre_m, pay_hucre)

    def merkez(gx, gy):
        return (min_e + (gx + 0.5) * hucre_m, min_n + (gy + 0.5) * hucre_m)

    def bloklu(gx, gy):
        if gx < 0 or gy < 0 or gx >= cols or gy >= rows:
            return True
        e, n = merkez(gx, gy)
        for (oe, on, r) in engeller:
            if math.hypot(e - oe, n - on) <= r:
                return True
        return False

    def yururken_gorunur_mu(gx, gy):
        return 0 <= gx < cols and 0 <= gy < rows and not bloklu(gx, gy)

    def e_ye_cevir(nokta_m):
        gx = (nokta_m[0] - min_e) / hucre_m - 0.5
        gy = (nokta_m[1] - min_n) / hucre_m - 0.5
        return gx, gy

    def gorus_hatti(a, b):
        """(a)-(b) grid koordinatlari arasinda engelsiz duz cizgi var mi?"""
        d = _uzaklik(a, b)
        adim = max(1, math.ceil(d * 4))
        for i in range(adim + 1):
            t = i / adim
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            if bloklu(math.floor(x), math.floor(y)):
                return False
        return True

    baslangic_g = e_ye_cevir(baslangic)
    hedef_g = e_ye_cevir(hedef)
    bg = (round(baslangic_g[0]), round(baslangic_g[1]))
    hg = (round(hedef_g[0]), round(hedef_g[1]))

    if bloklu(*bg) or bloklu(*hg):
        return RotaSonucu(None, 0, hucre_m)

    if bg == hg:
        # Baslangic ve hedef ayni hucreye dustu (birbirine cok yakinlar).
        # Genel dongude yol_m[0]/yol_m[-1] override'i TEK elemanli bir
        # listede birbirini ezerdi -- bu yuzden ayri, acik bir durum.
        return RotaSonucu([baslangic, hedef], 1, hucre_m)

    onceki_yol_g = [e_ye_cevir(p) for p in onceki_yol_m] if onceki_yol_m else None

    def histerezis_cezasi(gx, gy):
        if not onceki_yol_g or histerezis_agirligi <= 0.0 or len(onceki_yol_g) < 2:
            return 0.0
        en_yakin = min(
            _nokta_dogru_mesafesi((gx, gy), onceki_yol_g[i - 1], onceki_yol_g[i])
            for i in range(1, len(onceki_yol_g))
        )
        return histerezis_agirligi * en_yakin

    DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]

    def komsular(node):
        out = []
        for dx, dy in DIRS:
            nx, ny = node[0] + dx, node[1] + dy
            if yururken_gorunur_mu(nx, ny):
                out.append((nx, ny))
        return out

    def geri_olustur(gelis, anahtar):
        yol = []
        k = anahtar
        while True:
            n, ebeveyn_k = gelis[k]
            yol.append(n)
            if ebeveyn_k == k:
                break
            k = ebeveyn_k
        yol.reverse()
        return yol

    def en_dusuk_f_cek(acik, f_skor):
        en_iyi_i, en_iyi_f = 0, math.inf
        for i, k in enumerate(acik):
            if f_skor[k] < en_iyi_f:
                en_iyi_f, en_iyi_i = f_skor[k], i
        return acik.pop(en_iyi_i)

    bas_k, hedef_k = bg, hg
    g_skor = {bas_k: 0.0}
    f_skor = {bas_k: _uzaklik(bg, hg)}
    gelis = {bas_k: (bg, bas_k)}
    acik = [bas_k]
    incelenen = 0

    while acik:
        simdi_k = en_dusuk_f_cek(acik, f_skor)
        incelenen += 1
        if simdi_k == hedef_k:
            yol_g = geri_olustur(gelis, simdi_k)
            yol_m = [merkez(x, y) for (x, y) in yol_g]
            yol_m[0] = baslangic
            yol_m[-1] = hedef
            return RotaSonucu(yol_m, incelenen, hucre_m)

        simdi = simdi_k
        _, ebeveyn_k = gelis[simdi_k]
        ebeveyn = ebeveyn_k if ebeveyn_k != simdi_k else None

        for komsu in komsular(simdi):
            komsu_k = komsu
            gorus_var = ebeveyn is not None and gorus_hatti(ebeveyn, komsu)
            temel_k = ebeveyn_k if gorus_var else simdi_k
            temel = ebeveyn if gorus_var else simdi
            aday_g = g_skor[temel_k] + _uzaklik(temel, komsu) + histerezis_cezasi(*komsu)

            if komsu_k not in g_skor or aday_g < g_skor[komsu_k]:
                g_skor[komsu_k] = aday_g
                f_skor[komsu_k] = aday_g + _uzaklik(komsu, hg)
                gelis[komsu_k] = (komsu, temel_k)
                if komsu_k not in acik:
                    acik.append(komsu_k)

    return RotaSonucu(None, incelenen, hucre_m)


def _nokta_dogru_mesafesi(p, a, b):
    abx, aby = b[0] - a[0], b[1] - a[1]
    uzunluk_kare = abx * abx + aby * aby
    if uzunluk_kare < 1e-9:
        return _uzaklik(p, a)
    t = ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / uzunluk_kare
    t = max(0.0, min(1.0, t))
    return _uzaklik(p, (a[0] + abx * t, a[1] + aby * t))


def yol_uzunlugu_m(yol_m):
    if not yol_m or len(yol_m) < 2:
        return 0.0
    return sum(_uzaklik(yol_m[i - 1], yol_m[i]) for i in range(1, len(yol_m)))


def yolda_nokta(yol_m, mesafe_m):
    """`yol_m` uzerinde baslangictan `mesafe_m` metre ilerideki noktayi
    dondurur (mesafe yol uzunlugunu asarsa yolun SONUNU dondurur).

    Bu, ucaga tum rotayi degil TEK bir setpoint gonderme mantiginin
    kalbi: her replan turunde sadece "1 tur boyunca ne kadar yol
    alacaksak o kadarlik" nokta cikariliyor (bkz. hss_kacinma_node)."""
    if not yol_m:
        return None
    if len(yol_m) == 1:
        return yol_m[0]
    kalan = max(0.0, mesafe_m)
    for i in range(1, len(yol_m)):
        a, b = yol_m[i - 1], yol_m[i]
        seg = _uzaklik(a, b)
        if kalan <= seg or i == len(yol_m) - 1:
            t = 0.0 if seg < 1e-9 else min(1.0, kalan / seg)
            return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        kalan -= seg
    return yol_m[-1]
