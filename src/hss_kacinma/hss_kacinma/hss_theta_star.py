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
    # True ise: ucagin SU ANKI konumu bir HSS bolgesinin icindeydi, rota
    # asil hedefe DEGIL, bolgeden CIKISA gidiyor (bkz. theta_star_rota).
    # Cagiran taraf (hss_kacinma_node) bunu AYRI ve DAHA CIDDI bir seviyede
    # loglamali -- normal kacinmadan farkli olarak burada ucak zaten
    # ihlal halinde.
    kacis_modu: bool = False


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


def nokta_poligon_icinde_mi(nokta, koseler):
    """Standart ray-casting nokta-poligon testi. `koseler`: [(e,n), ...]
    KAPALI OLMAYAN poligon (ilk/son nokta tekrar etmez, kod kendisi kapatir).

    NEDEN BU YONTEM: saat yonu/tersi (winding order) farketmez, ic ice
    olmayan basit poligonlarda dogru sonuc verir -- yarisma alani sinirinin
    kullanicinin haritada tikladigi SIRAYLA geldigi, ozel bir on-isleme
    gerektirmeyen en basit dogru cozum."""
    if len(koseler) < 3:
        return True  # tanimsiz/eksik poligon -- kisit yok sayilir (bkz. cagiranlar)
    x, y = nokta
    icinde = False
    n = len(koseler)
    j = n - 1
    for i in range(n):
        xi, yi = koseler[i]
        xj, yj = koseler[j]
        if (yi > y) != (yj > y):
            kesisim_x = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < kesisim_x:
                icinde = not icinde
        j = i
    return icinde


def _segment_en_yakin_nokta(p, a, b):
    """(a)-(b) dogru PARCASI uzerinde (p)'ye en yakin noktayi dondurur
    (t, [0,1] araligina kenetlenir -- segmentin UZANTISI degil, kendisi)."""
    abx, aby = b[0] - a[0], b[1] - a[1]
    uzunluk_kare = abx * abx + aby * aby
    if uzunluk_kare < 1e-9:
        return a
    t = ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / uzunluk_kare
    t = max(0.0, min(1.0, t))
    return (a[0] + abx * t, a[1] + aby * t)


def _poligon_sinirina_projekte_et(nokta, koseler, pay_m=1.0):
    """`nokta` poligonun DISINDAYSA, en yakin kenara projekte edip poligonun
    AGIRLIK MERKEZINE dogru pay_m kadar iceri iter.

    NEDEN AGIRLIK MERKEZINE DOGRU (kenarin normali yerine): kenar normali
    poligonun saat yonu/tersi olmasina gore ic/dis KARIsabilir (winding
    order bilgisi gerektirir); agirlik merkezine dogru itmek bu belirsizligi
    tamamen ortadan kaldirir -- hangi kenardan girersek girelim, merkeze
    dogru hareket HER ZAMAN "iceri" demektir (dis-bukey/non-convex uc
    durumlar haric, ki yarisma alani sinirlari pratikte bu kadar karmasik
    degil)."""
    if len(koseler) < 3:
        return nokta
    n = len(koseler)
    en_yakin, en_yakin_mesafe = None, math.inf
    for i in range(n):
        a, b = koseler[i], koseler[(i + 1) % n]
        aday = _segment_en_yakin_nokta(nokta, a, b)
        d = _uzaklik(nokta, aday)
        if d < en_yakin_mesafe:
            en_yakin_mesafe, en_yakin = d, aday
    merkez_e = sum(k[0] for k in koseler) / n
    merkez_n = sum(k[1] for k in koseler) / n
    dx, dy = merkez_e - en_yakin[0], merkez_n - en_yakin[1]
    uzunluk = math.hypot(dx, dy)
    if uzunluk < 1e-6:
        return en_yakin
    olcek = pay_m / uzunluk
    return (en_yakin[0] + dx * olcek, en_yakin[1] + dy * olcek)


def _erisilebilir_hedefe_projekte_et(hedef, engeller, sinir_koseleri=None,
                                      azami_deneme=8, pay_m=1.0):
    """`hedef` bir ya da daha fazla AKTIF engelin icindeyse VE/VEYA
    (`sinir_koseleri` verilmisse) yarisma alaninin DISINDAYSA, onu
    erisilebilir en yakin noktaya projekte eder.

    Iki tur "guvensizlik" var ve HER ADIMDA sadece BIRINI cozuyoruz --
    ic ice binen engel+sinir durumlarinda (nadir ama imkansiz degil:
    sinira COK yakin bir HSS bolgesi) bir adimda engelden kacinmak bizi
    sinirin disina itebilir, sonraki adim onu geri iceri cekebilir. Bu
    yuzden azami_deneme kadar dongu -- engel projeksiyonuyla AYNI mantik.

    Engel icin: engel MERKEZINDEN disari (asil hedefin yonu korunur).
    Sinir icin: en yakin kenara, poligon agirlik merkezine dogru iceri
    (bkz. `_poligon_sinirina_projekte_et`)."""
    nokta = hedef
    sinir_gecerli = sinir_koseleri and len(sinir_koseleri) >= 3
    for _ in range(azami_deneme):
        ihlal_eden = None
        for (oe, on, r) in engeller:
            if math.hypot(nokta[0] - oe, nokta[1] - on) <= r:
                ihlal_eden = (oe, on, r)
                break
        if ihlal_eden is not None:
            oe, on, r = ihlal_eden
            dx, dy = nokta[0] - oe, nokta[1] - on
            uzaklik = math.hypot(dx, dy)
            if uzaklik < 1e-6:
                # Tam merkezdeyiz -- yon matematiksel olarak belirsiz. Sabit
                # bir yon secip belirsizligi kiriyoruz (HANGI yonde
                # cikacagimiz onemli degil, ama HER TURDA AYNI yonu secmek
                # -- yoksa turdan tura farkli yon secilip histerezis/
                # kararlilik bozulur).
                dx, dy = 1.0, 0.0
                uzaklik = 1.0
            olcek = (r + pay_m) / uzaklik
            nokta = (oe + dx * olcek, on + dy * olcek)
            continue
        if sinir_gecerli and not nokta_poligon_icinde_mi(nokta, sinir_koseleri):
            nokta = _poligon_sinirina_projekte_et(nokta, sinir_koseleri, pay_m=pay_m)
            continue
        return nokta
    return nokta


def _nokta_engelde_mi(nokta, engeller):
    """(nokta) herhangi bir AKTIF engelin icinde mi -- IZGARADAN BAGIMSIZ,
    tam/surekli geometriyle kontrol eder (izgaranin grid-hucre-merkezi
    yaklasikligi DEGIL).

    NEDEN GEREKLI (canli SITL testinde bulunan bir hatanin duzeltmesi):
    ic arama icin kullanilan `bloklu()` bir grid HUCRESININ MERKEZINE
    bakar -- bu, A* aramasi icin yeterli bir yaklasiklik olsa da,
    "baslangic/hedef GERCEKTEN bir engelin icinde mi" gibi KRITIK bir
    guvenlik sorusu icin YANLIS SONUC verebilir. Sinira yakin bir nokta
    (orn. sinirdan sadece birkac metre DISARIDA, yani GUVENLI) dustugu
    grid hucresinin MERKEZI (hucre_m/2'ye kadar kayabilir) sinirin
    ICINE dusebilir -- canli testte GERCEKTEN yakalandi: ucak sinirdan
    58.6m uzaktayken (acikca GUVENLI), 15m'lik grid kuantalamasi onu
    yanlislikla "engelin icinde" sinifladirip gereksiz bir kacis/alarm
    modunu tetikledi."""
    return any(math.hypot(nokta[0] - oe, nokta[1] - on) <= r for (oe, on, r) in engeller)


def _nokta_guvensiz_mi(nokta, engeller, sinir_koseleri):
    """(nokta) ya bir engelin icinde YA DA (sinir_koseleri verilmisse)
    yarisma alaninin DISINDA mi -- ikisini TEK bir "guvensiz" kararina
    birlestirir. Grid'den bagimsiz, surekli geometri (bkz. `_nokta_engelde_mi`)."""
    if _nokta_engelde_mi(nokta, engeller):
        return True
    if (sinir_koseleri and len(sinir_koseleri) >= 3
            and not nokta_poligon_icinde_mi(nokta, sinir_koseleri)):
        return True
    return False


def theta_star_rota(baslangic, hedef, engeller, sinir_koseleri=None,
                     hucre_m=VARSAYILAN_HUCRE_M,
                     pay_hucre=VARSAYILAN_PAY_HUCRE,
                     onceki_yol_m=None,
                     histerezis_agirligi=VARSAYILAN_HISTEREZIS_AGIRLIGI):
    """Baslangictan hedefe, `engeller`den kacinan VE (verilmisse) `sinir_koseleri`
    ile cevrelenen yarisma alaninin ICINDE kalan bir Theta* rotasi hesaplar.

    baslangic, hedef : (e, n) yerel metre (aynı orijine gore)
    engeller          : [(e, n, efektif_yaricap_m), ...] -- SADECE aktif olanlar
    sinir_koseleri    : [(e, n), ...] yarisma alani siniri (kapali olmayan
                        poligon, ayni yerel duzlemde) ya da None -- None/3'ten
                        az kose ise sinir kisiti TAMAMEN yok sayilir (geriye
                        donuk uyumluluk: eski cagrilar bu parametreyi hic
                        bilmez). Alanin DISI, HSS bolgeleriyle AYNI aramada,
                        AYNI maliyette "engel" sayilir -- ayri bir katman
                        degil (bkz. CLAUDE.md ile konusulan karar).
    onceki_yol_m      : bir onceki turun rotasi ([(e,n), ...]) ya da None --
                        histerezis referansi (bkz. modul docstring'i)
    histerezis_agirligi: 0 ise histerezis tamamen kapali (metre basi ek maliyet
                        carpani; birimi "maliyet metresi / sapma metresi")

    Doner: RotaSonucu. Rota bulunamazsa `.yol_m` None olur -- ama SADECE iki
    durumda: (1) BASLANGIC (ucagin su anki konumu) guvensizse (bir engelin
    icinde YA DA alanin disinda) ve GUVENLI bir cikis noktasi bile
    bulunamiyorsa, (2) hedef guvensizse VE projeksiyondan (bkz.
    `_erisilebilir_hedefe_projekte_et`) SONRA bile ulasilamiyorsa (tamamen
    kusatilmis, pratikte cok nadir). Baslangic/hedefin guvensiz olmasi TEK
    BASINA None DONDURMEZ -- bu fonksiyon o durumda otomatik olarak en
    yakin guvenli noktaya projekte eder (asagida).
    """
    min_e, min_n, cols, rows, hucre_m = _izgara_kur(baslangic, hedef, engeller, hucre_m, pay_hucre)

    def merkez(gx, gy):
        return (min_e + (gx + 0.5) * hucre_m, min_n + (gy + 0.5) * hucre_m)

    sinir_gecerli = sinir_koseleri and len(sinir_koseleri) >= 3

    def bloklu(gx, gy):
        if gx < 0 or gy < 0 or gx >= cols or gy >= rows:
            return True
        e, n = merkez(gx, gy)
        for (oe, on, r) in engeller:
            if math.hypot(e - oe, n - on) <= r:
                return True
        # Yarisma alani sinirinin DISI da bir "engel" -- ayni A* aramasina,
        # ayni maliyette dahil (bkz. modul basi / CLAUDE.md ile konusulan
        # karar: ayri bir katman degil, HSS bolgeleriyle AYNI kisit).
        if sinir_gecerli and not nokta_poligon_icinde_mi((e, n), sinir_koseleri):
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

    # NOT: baslangic/hedef icin guvensizlik SUREKLI geometriyle kontrol
    # edilir (`_nokta_guvensiz_mi`), IZGARA HUCRESI ile DEGIL -- bkz. o
    # fonksiyonun docstring'i (canli SITL testinde bulunan bir hatanin
    # duzeltmesi: grid kuantalamasi acikca GUVENLI bir noktayi yanlislikla
    # "engelin icinde" sinifliyordu). "Guvensiz" iki sekilde olur: bir
    # engelin icinde OLMAK ya da (sinir_koseleri verilmisse) yarisma
    # alaninin DISINDA olmak -- ikisi de AYNI kacinma/cikis mantigini
    # tetikler (bkz. `_nokta_guvensiz_mi`).
    if _nokta_guvensiz_mi(baslangic, engeller, sinir_koseleri):
        # Ucagin SU ANKI konumu guvensiz -- bir HSS bolgesinin icinde ya
        # da alanin disinda. Takip gecikmesi, gec HSS aktivasyonu ya da
        # (canli testte gozlemlendigi gibi) daha ONCEKI bir kacinma
        # hatasi yuzunden olabilir. Bu ARTIK "rota bulunamadi, pes et"
        # degil: asil hedefi UNUTUP, sadece EN KISA yoldan GUVENLI bolgeye
        # DONUSE rota cikariyoruz (guvenlik, gorevden HER ZAMAN once
        # gelir). `kacis_modu=True` cagiran tarafa (hss_kacinma_node)
        # bunun normal bir kacinma degil, AKTIF BIR IHLALDEN cikis
        # oldugunu, daha yuksek sesle loglanmasi gerektigini bildirir.
        for pay_denemesi in (hucre_m, hucre_m * 2, hucre_m * 3):
            cikis = _erisilebilir_hedefe_projekte_et(
                baslangic, engeller, sinir_koseleri=sinir_koseleri, pay_m=pay_denemesi)
            if not _nokta_guvensiz_mi(cikis, engeller, sinir_koseleri):
                return RotaSonucu([baslangic, cikis], 0, hucre_m, kacis_modu=True)
        # Cikis noktasi bile guvensiz -- ucak TAMAMEN kusatilmis (pek nadir).
        # Bu GERCEKTEN cozumsuz bir durum, BULUNAMADI donmek dogru.
        return RotaSonucu(None, 0, hucre_m)

    if _nokta_guvensiz_mi(hedef, engeller, sinir_koseleri):
        # ISTENEN hedefin KENDISI guvensiz -- orn. takip ettigimiz "yuva"
        # noktasi HSS'den/sinirdan HABERSIZ hesaplaniyor ve bir bolgenin
        # uzerine ya da alanin disina dusebiliyor (CANLI SITL testinde
        # GERCEKTEN gozlemlendi). Boyle bir durumda "rota bulunamadi" deyip
        # PES ETMEK tehlikeli: hicbir taze oneri gelmeyince consumer (bkz.
        # uav_takip_node bayatlama mantigi) TAM DA kacinmaya calistigimiz
        # HAM hedefe geri donuyordu. Bunun yerine hedefi en yakin GUVENLI
        # noktaya (bolge sinirinin disina VE/VEYA alanin icine) projekte
        # edip ORAYA rota cikariyoruz -- ucak asil hedefine ULASAMAZ ama
        # ona MUMKUN OLDUGUNCA YAKIN, guvenli bir noktada bekler/dolanir.
        # NEDEN pay_m HUCRE BOYUNA GORE ARTIYOR: sinirin SADECE 1m disina
        # (varsayilan pay_m) cikmak, IZGARA KUANTALAMASI yuzunden yetersiz
        # kalabilir -- o noktanin dustugu hucrenin MERKEZI, hucre_m genis
        # oldugunda (orn. 15m) hala engelin efektif yaricapi icinde
        # kalabilir (bu, testte GERCEKTEN yakalandi). Bu yuzden bloklu
        # cikarsa payı bir hucre daha genisletip TEKRAR deniyoruz -- en
        # fazla birkac hucre genisliginde bir "guvenlik marjini" ekler,
        # asil hedeften onemli bir sapma yaratmaz.
        for pay_denemesi in (hucre_m, hucre_m * 2, hucre_m * 3):
            hedef = _erisilebilir_hedefe_projekte_et(
                hedef, engeller, sinir_koseleri=sinir_koseleri, pay_m=pay_denemesi)
            if not _nokta_guvensiz_mi(hedef, engeller, sinir_koseleri):
                break
        else:
            # Projeksiyon sonrasi bile guvensiz -- pek nadir (orn. cok
            # sayida ust uste binen bolge tarafindan tamamen kusatilmis
            # bir nokta). Gercekten cikilacak yer yoksa BULUNAMADI donmek
            # dogru cagri.
            return RotaSonucu(None, 0, hucre_m)

    # bg/hg (grid indisleri) SADECE simdi hesaplaniyor -- olasi hedef
    # projeksiyonundan SONRA, A* aramasinin baslangic/bitis anahtarlari
    # olarak. Blokluluk KARARI zaten yukarida SUREKLI geometriyle verildi;
    # buradaki grid indeksleri sadece aramanin ic calismasi icindir.
    baslangic_g = e_ye_cevir(baslangic)
    bg = (round(baslangic_g[0]), round(baslangic_g[1]))
    hedef_g = e_ye_cevir(hedef)
    hg = (round(hedef_g[0]), round(hedef_g[1]))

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


def _segment_sinir_icinde_mi(a, b, sinir_koseleri, ornek_sayisi=6):
    """(a)-(b) dogru parcasi BOYUNCA (sadece uc noktalarda degil) her
    ornek nokta yarisma alaninin icinde mi? Non-convex bir sinirda iki
    UC nokta icerde olsa bile aralarindaki duz cizgi disariya cikabilir
    -- bu yuzden ara noktalari da orneklemek gerekiyor (Theta*'in kendi
    ic `gorus_hatti` kontrolüyle ayni fikir)."""
    if not sinir_koseleri or len(sinir_koseleri) < 3:
        return True
    for i in range(ornek_sayisi + 1):
        t = i / ornek_sayisi
        p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        if not nokta_poligon_icinde_mi(p, sinir_koseleri):
            return False
    return True


def guvenli_ileri_nokta(yol_m, engeller, azami_mesafe_m, sinir_koseleri=None, adim_m=2.0):
    """`yol_m` uzerinde, BASLANGICTAN GORUS HATTI hala ACIK kalan (hem
    engellerden hem -- verilmisse -- yarisma alani sinirindan) en uzak
    noktayi dondurur (azami_mesafe_m ile sinirli).

    NEDEN GEREKLI (canli SITL testinde bulunan bir hatanin duzeltmesi):
    `yolda_nokta` SADECE rota UZUNLUGUNA gore nokta secer -- rota bir
    engelin ETRAFINDAN donuyorsa, "yayin ufku" kadar ileri gidildiginde
    donusun DIGER TARAFINA (engelin arkasina) duson bir nokta cikabilir.
    O nokta TEK BASINA guvenli olsa da, ucagin SU ANKI konumundan oraya
    DUZ CIZGIYLE gitmesi (ArduPilot GUIDED modda tam olarak budur) engelin
    TAM ORTASINDAN gecebilir -- rotanin KENDISI degil, ona giden DUZ
    CIZGI tehlikeli olur. Bu fonksiyon: baslangictan GORUS HATTI hala
    acik olan en uzak noktayi verir; donus koseye gelince daha ileri
    gitmeyi durdurur, bir sonraki (hizli) replan turunde ucak koseye
    yaklastikca nokta otomatik ilerler.

    NOT: kacis modunda (bkz. hss_kacinma_node) KULLANILMAZ -- baslangic
    zaten bir engelin icinde oldugu icin BASLANGICTAN her segment
    "engele yakin" sayilir, bu fonksiyon 0 ilerleme donerdi. Kacis rotasi
    zaten dogrudan (2 nokta, engelin disina projekte edilmis) oldugu icin
    orada dogrudan rotanin SONU kullanilir."""
    if not yol_m:
        return None
    baslangic = yol_m[0]
    if len(yol_m) == 1:
        return baslangic

    def serbest_mi(nokta):
        engel_serbest = all(
            _nokta_dogru_mesafesi((oe, on), baslangic, nokta) > r
            for (oe, on, r) in engeller
        )
        return engel_serbest and _segment_sinir_icinde_mi(baslangic, nokta, sinir_koseleri)

    toplam = yol_uzunlugu_m(yol_m)
    azami = max(0.0, min(azami_mesafe_m, toplam))
    en_iyi = baslangic
    mesafe = 0.0
    while mesafe < azami:
        mesafe = min(mesafe + adim_m, azami)
        aday = yolda_nokta(yol_m, mesafe)
        if aday is None or not serbest_mi(aday):
            break
        en_iyi = aday
    return en_iyi
