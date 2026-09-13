#!/usr/bin/env python3
"""hss_harita_sunucusu
---------------------
HSS bölgelerini GERÇEK bir harita (OpenStreetMap) üzerinde görüp
tıklayarak ekleyip/kaldırabileceğin, uçakların CANLI konumunu da aynı
haritada gösteren yerel bir web arayüzü.

NEDEN AYRI BİR ARAÇ (Tkinter form yerine)
------------------------------------------
İlk sürüm (hss_bolge_duzenleyici.py) bilinçli olarak liste+form tabanlıydı
("yarışma günü elindeki bilgi zaten kesin lat/lon"). Ama bir sahne
KURARKEN/test EDERKEN "şurası" demek çok daha doğal -- bunun için gerçek
bir harita ve uçakların nerede olduğunu görmek gerekiyor. Bu yüzden ayrı,
DAHA GÖRSEL bir araç: tek dosyada hem küçük bir HTTP sunucusu hem de
ROS abonelikleri.

NEDEN ROSBRIDGE DEĞİL DE BÖYLE
--------------------------------
Tarayıcı doğrudan ROS'a bağlanamaz -- ya rosbridge_suite (yeni, ağır bir
bağımlılık, CLAUDE.md #37: "zaten basit bir çözüm var mı?") ya da kendi
küçük köprümüz. rclpy zaten paketin sabit bağımlılığı, stdlib
`http.server` da Python'da hazır -- yeni HİÇBİR bağımlılık eklemeden aynı
süreçte hem ROS'u dinleyip hem HTTP'den JSON servis edebiliyoruz.

VERİ AKIŞI
-----------
    ucak navsat/vfr_hud topic'leri  ─┐
    hss_kacinma/durum               ─┼─> (kilitli, thread-safe durum) ─> GET /api/telemetri
    hss_kacinma/onerilen_hedef      ─┤
    uav_takip/predicted_waypoint    ─┘

    hss_bolgeleri.json   <───────────── GET/POST /api/bolgeler (tarayıcıdan)
    yarisma_alani.json   <───────────── GET/POST /api/alan (tarayıcıdan)

YARIŞMA ALANI (gerçek bir Theta* kısıtı -- bkz. hss_theta_star.py)
------------------------------------------------------------
HSS bölgelerinden AYRI bir kavram: dairesel değil, haritadan tıklayarak
çizilen bir POLİGON (köşe noktaları). `hss_kacinma_node` bunu okuyup
alanın DIŞINI, HSS bölgeleriyle AYNI Theta* aramasında "engel" sayıyor
(sinir_koseleri) -- burada sadece ÇİZİM/kaydetme arayüzü var, kısıt
mantığının kendisi bu dosyada DEĞİL.

GUIDED HEDEFİ (ham, HSS'den habersiz -- uav_takip_node'un debug_pub'u)
------------------------------------------------------------------------
`uav_takip/predicted_waypoint`, uav_takip_node'un HSS düzeltmesinden
ÖNCE hesapladığı "yuva" (trail-slot) noktasıdır -- yani HSS aktif
olsun olmasın HER ZAMAN yayınlanır. Bunu haritada "önerilen hedef"
(HSS'in düzelttiği nokta, yeşil) ile YAN YANA göstermek, ikisi
arasındaki farkı -- yani HSS'in ne kadar düzeltme yaptığını -- görünür
kılar. Daha önce Downloads/TAKIP_SISTEMI_PAKET'teki bağımsız bir
matplotlib aracı (`takip_gorsellestir.py`) bunu ayrı bir pencerede
gösteriyordu; aynı topic, aynı fikir, burada haritanın parçası.

Kullanım:
    ros2 run hss_kacinma hss_harita --ros-args \\
        -p bolgeler_dosyasi:=/path/to/hss_bolgeleri.json \\
        -p ucaklar:="['uav1:uav1/mavros/global_position/global','uav2:uav2/mavros/global_position/global']"
    Sonra tarayıcıda: http://localhost:8765
"""

import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from mavros_msgs.msg import VfrHud
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from hss_kacinma.hss_bolge import bolge_dosyasi_yaz

VARSAYILAN_UCAKLAR = [
    'uav1:uav1/mavros/global_position/global',
    'uav2:uav2/mavros/global_position/global',
]
# SITL'in kendi varsayılan ev konumu (ArduPilot CMAC pisti, Canberra) --
# hiç telemetri gelmeden önce haritanın nereyi göstereceğini biliyoruz.
VARSAYILAN_MERKEZ_LAT = -35.363
VARSAYILAN_MERKEZ_LON = 149.165


def _varsayilan_dosya_yolu(dosya_adi):
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('hss_kacinma'), 'config', dosya_adi)
    except Exception:
        return ''


class HaritaNode(Node):

    def __init__(self):
        super().__init__('hss_harita_sunucusu')

        self.declare_parameter('bolgeler_dosyasi', _varsayilan_dosya_yolu('hss_bolgeleri.json'))
        self.declare_parameter('alan_dosyasi', _varsayilan_dosya_yolu('yarisma_alani.json'))
        self.declare_parameter('ucaklar', VARSAYILAN_UCAKLAR)
        self.declare_parameter('durum_topic', 'hss_kacinma/durum')
        self.declare_parameter('onerilen_hedef_topic', 'hss_kacinma/onerilen_hedef')
        # uav_takip_node'un debug_pub'u -- HSS DÜZELTMESİNDEN ÖNCEKİ ham
        # "yuva" (trail-slot) hedefi. HSS aktif olsun olmasın HER ZAMAN
        # yayınlanır (bkz. modül docstring'i). "önerilen hedef" ile yan
        # yana göstermek HSS'in ne kadar düzelttiğini görünür kılar.
        self.declare_parameter('guided_hedef_topic', 'uav_takip/predicted_waypoint')
        self.declare_parameter('port', 8765)

        self.dosya_yolu = self.get_parameter('bolgeler_dosyasi').value
        self.alan_dosya_yolu = self.get_parameter('alan_dosyasi').value
        ucaklar_ham = list(self.get_parameter('ucaklar').value)
        durum_topic = self.get_parameter('durum_topic').value
        onerilen_hedef_topic = self.get_parameter('onerilen_hedef_topic').value
        guided_hedef_topic = self.get_parameter('guided_hedef_topic').value
        self.port = int(self.get_parameter('port').value)

        self._kilit = threading.Lock()
        self._ucaklar = {}
        self._durum = None
        self._onerilen = None
        self._guided_hedef = None
        self._veri = self._dosyadan_yukle()
        self._alan = self._alan_dosyadan_yukle()

        for giris in ucaklar_ham:
            if ':' not in giris:
                self.get_logger().warn(f"'ucaklar' girisi gecersiz (isim:topic bekleniyor): {giris}")
                continue
            isim, topic = giris.split(':', 1)
            self._ucaklar[isim] = {'lat': None, 'lon': None, 'heading': None}
            self.create_subscription(
                NavSatFix, topic, self._navsat_cb_uret(isim), qos_profile_sensor_data)
            ns = topic.split('/')[0]
            self.create_subscription(
                VfrHud, f'{ns}/mavros/vfr_hud', self._vfr_cb_uret(isim), qos_profile_sensor_data)

        self.create_subscription(String, durum_topic, self._durum_cb, 10)
        self.create_subscription(
            NavSatFix, onerilen_hedef_topic, self._onerilen_cb, qos_profile_sensor_data)
        self.create_subscription(
            NavSatFix, guided_hedef_topic, self._guided_hedef_cb, qos_profile_sensor_data)

        self.get_logger().info(
            f"Baslatildi. Ucaklar: {list(self._ucaklar.keys())} | "
            f"bolge dosyasi: '{self.dosya_yolu}' | alan dosyasi: '{self.alan_dosya_yolu}' "
            f"({len(self._alan)} kose) | http://localhost:{self.port}")

    # ---------- abonelikler (ROS thread'inde calisir) ----------

    def _navsat_cb_uret(self, isim):
        def cb(msg):
            with self._kilit:
                self._ucaklar[isim]['lat'] = msg.latitude
                self._ucaklar[isim]['lon'] = msg.longitude
        return cb

    def _vfr_cb_uret(self, isim):
        def cb(msg):
            with self._kilit:
                self._ucaklar[isim]['heading'] = msg.heading
        return cb

    def _durum_cb(self, msg):
        try:
            durum = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._kilit:
            self._durum = durum

    def _onerilen_cb(self, msg):
        with self._kilit:
            self._onerilen = {'lat': msg.latitude, 'lon': msg.longitude}

    def _guided_hedef_cb(self, msg):
        with self._kilit:
            self._guided_hedef = {'lat': msg.latitude, 'lon': msg.longitude}

    # ---------- dosya G/Ç ----------

    def _dosyadan_yukle(self):
        if self.dosya_yolu and os.path.exists(self.dosya_yolu):
            with open(self.dosya_yolu) as f:
                veri = json.load(f)
        else:
            veri = {'bolgeler': []}
        veri.setdefault('bolgeler', [])
        return veri

    def _alan_dosyadan_yukle(self):
        if self.alan_dosya_yolu and os.path.exists(self.alan_dosya_yolu):
            with open(self.alan_dosya_yolu) as f:
                veri = json.load(f)
            return list(veri.get('koseler', []))
        return []

    # ---------- HTTP handler'in cagirdigi, thread-safe erisim ----------

    def telemetri_al(self):
        with self._kilit:
            ucaklar = [
                {'isim': isim, 'lat': v['lat'], 'lon': v['lon'], 'heading': v['heading']}
                for isim, v in self._ucaklar.items() if v['lat'] is not None
            ]
            return {
                'ucaklar': ucaklar,
                'durum': self._durum,
                'onerilen': self._onerilen,
                'guided_hedef': self._guided_hedef,
                'varsayilan_merkez': {'lat': VARSAYILAN_MERKEZ_LAT, 'lon': VARSAYILAN_MERKEZ_LON},
            }

    def bolgeleri_al(self):
        with self._kilit:
            return list(self._veri['bolgeler'])

    def bolgeleri_kaydet(self, bolgeler):
        if not self.dosya_yolu:
            raise RuntimeError('bolgeler_dosyasi parametresi tanimli degil')
        with self._kilit:
            self._veri['bolgeler'] = bolgeler
            # Atomik yazim SART: hss_kacinma_node bu dosyayi calisirken
            # yeniden okuyor, yarim bir dosya ona "bolge yok" gibi gorunur.
            bolge_dosyasi_yaz(self.dosya_yolu, self._veri)
        self.get_logger().info(
            f'{len(bolgeler)} bolge kaydedildi -> {self.dosya_yolu} '
            f'(calisan hss_kacinma_node bunu kendiliginden yeniden yukler)')

    def alani_al(self):
        with self._kilit:
            return list(self._alan)

    def alani_kaydet(self, koseler):
        if not self.alan_dosya_yolu:
            raise RuntimeError('alan_dosyasi parametresi tanimli degil')
        with self._kilit:
            self._alan = koseler
            bolge_dosyasi_yaz(self.alan_dosya_yolu, {'koseler': koseler})
        self.get_logger().info(
            f'Yarisma alani kaydedildi ({len(koseler)} kose) -> {self.alan_dosya_yolu}')


def _handler_sinifi_uret(node):
    class Handler(BaseHTTPRequestHandler):

        def log_message(self, fmt, *args):
            pass  # node zaten kendi loglarini basiyor, HTTP erisim logu gurultu

        def _json_gonder(self, obj, kod=200):
            govde = json.dumps(obj).encode('utf-8')
            self.send_response(kod)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(govde)))
            self.end_headers()
            self.wfile.write(govde)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                govde = HTML_SAYFA.encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(govde)))
                self.end_headers()
                self.wfile.write(govde)
            elif self.path == '/api/telemetri':
                self._json_gonder(node.telemetri_al())
            elif self.path == '/api/bolgeler':
                self._json_gonder({'bolgeler': node.bolgeleri_al()})
            elif self.path == '/api/alan':
                self._json_gonder({'koseler': node.alani_al()})
            else:
                self.send_response(404)
                self.end_headers()

        def do_POST(self):
            if self.path not in ('/api/bolgeler', '/api/alan'):
                self.send_response(404)
                self.end_headers()
                return
            uzunluk = int(self.headers.get('Content-Length', 0))
            govde = self.rfile.read(uzunluk)
            try:
                veri = json.loads(govde)
                if self.path == '/api/bolgeler':
                    node.bolgeleri_kaydet(veri['bolgeler'])
                else:
                    node.alani_kaydet(veri['koseler'])
                self._json_gonder({'tamam': True})
            except (json.JSONDecodeError, KeyError, RuntimeError, OSError) as e:
                self._json_gonder({'tamam': False, 'hata': str(e)}, 400)

    return Handler


HTML_SAYFA = r"""<!doctype html>
<html lang="tr">
<head>
<meta charset="utf-8">
<title>HSS Harita</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css">
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>
  :root { --border:#d7dee5; --text-dim:#55636f; --accent:#1c5fc9; --danger:#c73a2f; --bg:#f7f9fb; }
  * { box-sizing: border-box; }
  body { margin:0; font-family: system-ui, sans-serif; display:flex; height:100vh; background:var(--bg); }
  #harita { flex:1; height:100%; }
  #panel { width: 300px; border-left:1px solid var(--border); background:#fff; display:flex; flex-direction:column; padding:14px; gap:12px; overflow-y:auto; }
  h1 { font-size:15px; margin:0; }
  .alt-baslik { font-size:11px; text-transform:uppercase; letter-spacing:.04em; color:var(--text-dim); margin: 6px 0 4px; }
  .satir { display:flex; align-items:center; gap:6px; font-size:13px; }
  .satir label { width:110px; color:var(--text-dim); font-size:12px; }
  input[type=text], input[type=number] { flex:1; padding:5px 7px; border:1px solid var(--border); border-radius:5px; font-size:13px; }
  button { padding:7px 10px; border:1px solid var(--border); border-radius:6px; background:#f2f4f7; cursor:pointer; font-size:12.5px; }
  button.primary { border-color:var(--accent); color:var(--accent); font-weight:600; }
  button.danger { border-color:var(--danger); color:var(--danger); }
  #durum-rozet { padding:6px 8px; border-radius:6px; font-size:12.5px; font-weight:600; text-align:center; }
  #durum-rozet.guvenli { background:#e5f6ee; color:#0f8a5f; }
  #durum-rozet.tehlike { background:#fdeceb; color:var(--danger); }
  #durum-rozet.bilinmiyor { background:#f1f3f5; color:var(--text-dim); }
  #bolge-liste { display:flex; flex-direction:column; gap:6px; }
  .bolge-satir { border:1px solid var(--border); border-radius:6px; padding:7px 8px; font-size:12.5px; display:flex; justify-content:space-between; align-items:center; gap:6px; }
  .bolge-satir .isim { font-weight:600; }
  .bolge-satir .aksiyonlar { display:flex; gap:4px; }
  .bolge-satir button { padding:3px 7px; font-size:11px; }
  #kayit-durumu { font-size:11.5px; color:var(--text-dim); text-align:center; }
  #hint { font-size:11.5px; color:var(--text-dim); line-height:1.5; }
  .lejant { display:flex; gap:10px; font-size:11px; color:var(--text-dim); flex-wrap:wrap; }
  .lejant span { display:flex; align-items:center; gap:4px; }
  .nokta { width:9px; height:9px; border-radius:50%; display:inline-block; }
</style>
</head>
<body>
  <div id="harita"></div>
  <div id="panel">
    <h1>HSS Harita</h1>
    <div id="durum-rozet" class="bilinmiyor">Durum bilinmiyor</div>
    <div class="lejant">
      <span><i class="nokta" style="background:#1c5fc9"></i>uçaklar (mavi/turuncu/...)</span>
      <span><i class="nokta" style="background:#c73a2f"></i>HSS bölgesi</span>
      <span><i class="nokta" style="background:#0f8a5f"></i>önerilen hedef (HSS düzeltmeli)</span>
      <span><i style="color:#c73a2f;font-weight:800;font-size:13px">&times;</i>GUIDED hedefi (ham)</span>
      <span><i style="width:14px;height:0;border-top:2px dashed #7a4fc9;display:inline-block"></i>yarışma alanı</span>
    </div>
    <div id="hint">Boş bir noktaya tıkla → yeni HSS ekle. Mevcut bir daireye tıkla → sil / aktif-pasif yap.</div>

    <div class="alt-baslik">Yeni bölge varsayılanı</div>
    <div class="satir"><label>Yarıçap (m)</label><input type="number" id="varsayilan-yaricap" value="60" min="5"></div>
    <div class="satir"><label>Güvenlik payı (m)</label><input type="number" id="varsayilan-pay" value="20" min="0"></div>

    <div class="alt-baslik">Bölgeler</div>
    <div id="bolge-liste"></div>

    <div class="alt-baslik">Yarışma alanı sınırı</div>
    <div id="alan-hint" style="font-size:11.5px;color:var(--text-dim);line-height:1.5">
      HSS bölgeleriyle AYNI kaçınma hesabına girer (alanın dışı = engel).
      "Çizmeye başla"ya bas, haritada sınır köşelerine sırayla tıkla,
      "Bitir" ile kapat.
    </div>
    <div class="satir" style="gap:5px">
      <button id="btn-alan-cizmeye-basla" style="flex:1">Çizmeye Başla</button>
      <button id="btn-alan-bitir" style="flex:1" disabled>Bitir</button>
    </div>
    <button id="btn-alan-temizle" class="danger">Alanı Temizle</button>

    <div style="flex:1"></div>
    <button id="btn-ucaklara-git">Uçaklara Git</button>
    <button class="primary" id="btn-kaydet">Kaydet</button>
    <button id="btn-yenile">Diskten Yeniden Yükle</button>
    <div id="kayit-durumu">yükleniyor...</div>
  </div>

<script>
(function () {
  'use strict';

  var map = L.map('harita').setView([-35.363, 149.165], 16);
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxZoom: 19,
    attribution: '&copy; OpenStreetMap katkıda bulunanlar'
  }).addTo(map);

  var bolgeler = [];       // {isim, merkez_lat, merkez_lon, yaricap_m, guvenlik_payi_m, aktif}
  var katmanlar = {};      // isim -> {efektif: L.circle, taban: L.circle}
  var ucakIsaretleri = {}; // isim -> L.marker
  var onerilenIsaret = null;
  var guidedHedefIsaret = null;  // ham GUIDED hedefi (HSS'den ONCE, debug_pub) -- takip_gorsellestir.py'nin haritadaki karsiligi
  var kirli = false;
  var ilkMerkezlemeYapildi = false;
  var sayacIsim = 1;

  // ---------- yarışma alanı (poligon, sadece görsel) ----------
  var alanKoseleri = [];      // [{lat, lon}, ...] -- KAYDEDİLMİŞ/son durum
  var alanKatmani = null;     // L.polygon -- kaydedilmiş/tamamlanmış hali
  var alanCizimModu = false;
  var alanCizimKoseleri = []; // çizim SIRASINDAKİ taslak köşeler
  var alanCizimCizgisi = null;    // L.polyline -- taslak önizleme
  var alanCizimIsaretleri = [];   // L.circleMarker[] -- taslak köşe noktaları

  function alanCiz() {
    if (alanKatmani) { map.removeLayer(alanKatmani); alanKatmani = null; }
    if (alanKoseleri.length >= 2) {
      alanKatmani = L.polygon(alanKoseleri.map(function (k) { return [k.lat, k.lon]; }), {
        color: '#7a4fc9', weight: 2, dashArray: '6 5', fill: false
      }).addTo(map);
    }
  }

  function alanTaslakCiz() {
    if (alanCizimCizgisi) { map.removeLayer(alanCizimCizgisi); alanCizimCizgisi = null; }
    alanCizimIsaretleri.forEach(function (m) { map.removeLayer(m); });
    alanCizimIsaretleri = alanCizimKoseleri.map(function (k) {
      return L.circleMarker([k.lat, k.lon], { radius: 4, color: '#7a4fc9', fillColor: '#7a4fc9', fillOpacity: 1 }).addTo(map);
    });
    if (alanCizimKoseleri.length >= 1) {
      alanCizimCizgisi = L.polyline(alanCizimKoseleri.map(function (k) { return [k.lat, k.lon]; }), {
        color: '#7a4fc9', weight: 2, dashArray: '3 4'
      }).addTo(map);
    }
  }

  function alanCizmeyeBasla() {
    alanCizimModu = true;
    alanCizimKoseleri = [];
    alanTaslakCiz();
    document.getElementById('btn-alan-cizmeye-basla').disabled = true;
    document.getElementById('btn-alan-bitir').disabled = false;
    document.getElementById('alan-hint').textContent =
      'Çizim modundasın: haritaya sırayla tıklayıp köşe ekle, bitince "Bitir"e bas.';
  }

  function alanCizimiBitir() {
    alanCizimModu = false;
    document.getElementById('btn-alan-cizmeye-basla').disabled = false;
    document.getElementById('btn-alan-bitir').disabled = true;
    document.getElementById('alan-hint').textContent =
      'HSS bölgeleriyle AYNI kaçınma hesabına girer (alanın dışı = engel). '
      + '"Çizmeye başla"ya bas, haritada sınır köşelerine sırayla tıkla, "Bitir" ile kapat.';
    if (alanCizimKoseleri.length < 3) {
      // 3'ten az köşeyle kapatılabilir bir alan yok -- taslağı sessizce at.
      if (alanCizimKoseleri.length > 0) alert('En az 3 köşe gerekiyor, çizim iptal edildi.');
      alanCizimKoseleri = [];
      alanTaslakCiz();
      return;
    }
    alanKoseleri = alanCizimKoseleri;
    alanCizimKoseleri = [];
    alanTaslakCiz();
    alanCiz();
    isaretle();
  }

  function alanTemizle() {
    if (!alanKoseleri.length && !alanCizimKoseleri.length) return;
    alanKoseleri = [];
    alanCizimKoseleri = [];
    alanCizimModu = false;
    document.getElementById('btn-alan-cizmeye-basla').disabled = false;
    document.getElementById('btn-alan-bitir').disabled = true;
    alanTaslakCiz();
    alanCiz();
    isaretle();
  }

  function renk(isim) {
    var palet = ['#1c5fc9', '#b9761f', '#0f8a7c', '#a83e78', '#6b52c9'];
    var h = 0;
    for (var i = 0; i < isim.length; i++) h = (h * 31 + isim.charCodeAt(i)) >>> 0;
    return palet[h % palet.length];
  }

  function kayitDurumuGoster() {
    document.getElementById('kayit-durumu').textContent =
      kirli ? 'Kaydedilmemiş değişiklik var' : 'Kaydedildi';
  }

  function isaretle() { kirli = true; kayitDurumuGoster(); }

  // ---------- bölge çizimi ----------

  function bolgeSil(isim) {
    bolgeler = bolgeler.filter(function (b) { return b.isim !== isim; });
    var k = katmanlar[isim];
    if (k) { map.removeLayer(k.efektif); map.removeLayer(k.taban); delete katmanlar[isim]; }
    isaretle();
    listeyiCiz();
  }

  function bolgeAktifPasifYap(isim) {
    var b = bolgeler.find(function (x) { return x.isim === isim; });
    if (!b) return;
    b.aktif = !b.aktif;
    isaretle();
    bolgeyiYenidenCiz(b);
    listeyiCiz();
  }

  function popupIcerigi(b) {
    var kutu = document.createElement('div');
    kutu.style.fontSize = '12.5px';
    kutu.innerHTML =
      '<b>' + b.isim + '</b><br>' +
      'r=' + b.yaricap_m + '+' + b.guvenlik_payi_m + ' m<br>' +
      (b.aktif ? 'AKTİF' : 'pasif') + '<br><br>';
    var btnToggle = document.createElement('button');
    btnToggle.textContent = b.aktif ? 'Pasif yap' : 'Aktif yap';
    btnToggle.onclick = function () { bolgeAktifPasifYap(b.isim); map.closePopup(); };
    var btnSil = document.createElement('button');
    btnSil.textContent = 'Sil'; btnSil.className = 'danger';
    btnSil.style.marginLeft = '6px';
    btnSil.onclick = function () { bolgeSil(b.isim); map.closePopup(); };
    kutu.appendChild(btnToggle); kutu.appendChild(btnSil);
    return kutu;
  }

  function bolgeyiYenidenCiz(b) {
    var eski = katmanlar[b.isim];
    if (eski) { map.removeLayer(eski.efektif); map.removeLayer(eski.taban); }
    var renkKod = b.aktif ? '#c73a2f' : '#9aa4b2';
    var taban = L.circle([b.merkez_lat, b.merkez_lon], {
      radius: b.yaricap_m, color: renkKod, weight: 1, dashArray: '4 4', fill: false, opacity: 0.7
    }).addTo(map);
    var efektif = L.circle([b.merkez_lat, b.merkez_lon], {
      radius: b.yaricap_m + b.guvenlik_payi_m, color: renkKod, weight: 1.5,
      fillColor: renkKod, fillOpacity: b.aktif ? 0.18 : 0.08
    }).addTo(map);
    efektif.bindPopup(function () { return popupIcerigi(b); });
    taban.bindPopup(function () { return popupIcerigi(b); });
    katmanlar[b.isim] = { efektif: efektif, taban: taban };
  }

  function tumBolgeleriCiz() {
    Object.keys(katmanlar).forEach(function (isim) {
      map.removeLayer(katmanlar[isim].efektif); map.removeLayer(katmanlar[isim].taban);
    });
    katmanlar = {};
    bolgeler.forEach(bolgeyiYenidenCiz);
  }

  function listeyiCiz() {
    var kutu = document.getElementById('bolge-liste');
    kutu.innerHTML = '';
    if (!bolgeler.length) {
      kutu.innerHTML = '<div style="color:#98a4ae;font-size:12px">Henüz bölge yok -- haritaya tıkla.</div>';
      return;
    }
    bolgeler.forEach(function (b) {
      var satir = document.createElement('div');
      satir.className = 'bolge-satir';
      satir.innerHTML =
        '<div><span class="isim">' + b.isim + '</span><br>' +
        '<span style="color:#8a97a3">r=' + b.yaricap_m + '+' + b.guvenlik_payi_m + 'm '
        + (b.aktif ? '(AKTİF)' : '(pasif)') + '</span></div>';
      var aksiyonlar = document.createElement('div');
      aksiyonlar.className = 'aksiyonlar';
      var btnGit = document.createElement('button');
      btnGit.textContent = 'Git'; btnGit.onclick = function () { map.setView([b.merkez_lat, b.merkez_lon], 17); };
      var btnToggle = document.createElement('button');
      btnToggle.textContent = b.aktif ? 'Pasif' : 'Aktif';
      btnToggle.onclick = function () { bolgeAktifPasifYap(b.isim); };
      var btnSil = document.createElement('button');
      btnSil.textContent = 'Sil'; btnSil.className = 'danger';
      btnSil.onclick = function () { bolgeSil(b.isim); };
      aksiyonlar.appendChild(btnGit); aksiyonlar.appendChild(btnToggle); aksiyonlar.appendChild(btnSil);
      satir.appendChild(aksiyonlar);
      kutu.appendChild(satir);
    });
  }

  map.on('click', function (e) {
    if (alanCizimModu) {
      alanCizimKoseleri.push({ lat: e.latlng.lat, lon: e.latlng.lng });
      alanTaslakCiz();
      return;
    }
    var yaricap = Math.max(5, Number(document.getElementById('varsayilan-yaricap').value) || 60);
    var pay = Math.max(0, Number(document.getElementById('varsayilan-pay').value) || 20);
    var isim = 'hss_' + (sayacIsim++);
    while (bolgeler.some(function (b) { return b.isim === isim; })) isim = 'hss_' + (sayacIsim++);
    var b = { isim: isim, merkez_lat: e.latlng.lat, merkez_lon: e.latlng.lng,
              yaricap_m: yaricap, guvenlik_payi_m: pay, aktif: true };
    bolgeler.push(b);
    bolgeyiYenidenCiz(b);
    listeyiCiz();
    isaretle();
  });

  // ---------- kaydet / yenile ----------

  function bolgeleriYukle() {
    fetch('/api/bolgeler').then(function (r) { return r.json(); }).then(function (d) {
      bolgeler = d.bolgeler || [];
      tumBolgeleriCiz();
      listeyiCiz();
      kirli = false; kayitDurumuGoster();
      // NOT: burada haritayi bolgeye ODAKLAMIYORUZ -- oncelik ucaklarda
      // (telemetriTazele icinde), cunku sahneyi anlamlandiran sey ucagin
      // nerede oldugu; bolge zaten listeden "Git" ile bulunabiliyor.
    });
  }

  function alaniYukle() {
    fetch('/api/alan').then(function (r) { return r.json(); }).then(function (d) {
      alanKoseleri = d.koseler || [];
      alanCiz();
    });
  }

  document.getElementById('btn-kaydet').addEventListener('click', function () {
    Promise.all([
      fetch('/api/bolgeler', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ bolgeler: bolgeler })
      }).then(function (r) { return r.json(); }),
      fetch('/api/alan', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ koseler: alanKoseleri })
      }).then(function (r) { return r.json(); })
    ]).then(function (sonuclar) {
      var hatalar = sonuclar.filter(function (d) { return !d.tamam; });
      if (!hatalar.length) { kirli = false; kayitDurumuGoster(); }
      else { alert('Kaydedilemedi: ' + hatalar.map(function (d) { return d.hata; }).join('; ')); }
    });
  });
  document.getElementById('btn-yenile').addEventListener('click', function () {
    if (kirli && !confirm('Kaydedilmemiş değişiklikler kaybolacak, emin misin?')) return;
    bolgeleriYukle();
    alaniYukle();
  });
  document.getElementById('btn-alan-cizmeye-basla').addEventListener('click', alanCizmeyeBasla);
  document.getElementById('btn-alan-bitir').addEventListener('click', alanCizimiBitir);
  document.getElementById('btn-alan-temizle').addEventListener('click', alanTemizle);
  document.getElementById('btn-ucaklara-git').addEventListener('click', function () {
    var isimler = Object.keys(ucakIsaretleri);
    if (!isimler.length) { alert('Henüz uçak telemetrisi gelmedi.'); return; }
    map.setView(ucakIsaretleri[isimler[0]].getLatLng(), 16);
  });

  // ---------- canlı telemetri ----------

  function ucakIkonu(renkKod, aci) {
    return L.divIcon({
      className: '', html:
        '<div style="width:0;height:0;border-left:7px solid transparent;border-right:7px solid transparent;' +
        'border-bottom:16px solid ' + renkKod + ';transform:rotate(' + (aci || 0) + 'deg);' +
        'transform-origin:50% 65%;filter:drop-shadow(0 0 1px #fff)"></div>',
      iconSize: [14, 16], iconAnchor: [7, 8]
    });
  }

  function telemetriTazele() {
    fetch('/api/telemetri').then(function (r) { return r.json(); }).then(function (d) {
      (d.ucaklar || []).forEach(function (u) {
        var aci = (u.heading === null || u.heading === undefined) ? 0 : u.heading;
        var ikon = ucakIkonu(renk(u.isim), aci);
        if (ucakIsaretleri[u.isim]) {
          ucakIsaretleri[u.isim].setLatLng([u.lat, u.lon]);
          ucakIsaretleri[u.isim].setIcon(ikon);
        } else {
          ucakIsaretleri[u.isim] = L.marker([u.lat, u.lon], { icon: ikon })
            .bindTooltip(u.isim, { permanent: true, direction: 'right', offset: [8, 0] })
            .addTo(map);
          if (!ilkMerkezlemeYapildi) { map.setView([u.lat, u.lon], 16); ilkMerkezlemeYapildi = true; }
        }
      });

      if (d.onerilen) {
        if (!onerilenIsaret) {
          onerilenIsaret = L.circleMarker([d.onerilen.lat, d.onerilen.lon], {
            radius: 6, color: '#0f8a5f', fillColor: '#0f8a5f', fillOpacity: 0.8
          }).bindTooltip('önerilen hedef (HSS düzeltmeli)').addTo(map);
        } else {
          onerilenIsaret.setLatLng([d.onerilen.lat, d.onerilen.lon]);
        }
      }

      // Ham GUIDED hedefi (HSS düzeltmesinden ÖNCE, uav_takip_node'un
      // debug_pub'u) -- önerilen hedefin YANINDA gösterip HSS'in ne kadar
      // düzelttiğini görünür kılıyor. HSS aktif olmasa bile yayınlanır.
      if (d.guided_hedef) {
        if (!guidedHedefIsaret) {
          guidedHedefIsaret = L.marker([d.guided_hedef.lat, d.guided_hedef.lon], {
            icon: L.divIcon({
              className: '', html:
                '<div style="font-size:20px;font-weight:800;line-height:16px;color:#c73a2f;' +
                'filter:drop-shadow(0 0 1px #fff)">&times;</div>',
              iconSize: [20, 16], iconAnchor: [10, 8]
            })
          }).bindTooltip('GUIDED hedefi (ham, HSS öncesi)').addTo(map);
        } else {
          guidedHedefIsaret.setLatLng([d.guided_hedef.lat, d.guided_hedef.lon]);
        }
      }

      var rozet = document.getElementById('durum-rozet');
      if (!d.durum) {
        rozet.className = 'bilinmiyor'; rozet.textContent = 'Durum bilinmiyor (hss_kacinma_node çalışmıyor mu?)';
      } else if (d.durum.guvenli) {
        rozet.className = 'guvenli'; rozet.textContent = 'GÜVENLİ';
      } else {
        rozet.className = 'tehlike';
        var parcalar = [];
        if (d.durum.ihlal_edilen && d.durum.ihlal_edilen.length) parcalar.push('İHLAL: ' + d.durum.ihlal_edilen.join(', '));
        if (d.durum.risk_altinda && d.durum.risk_altinda.length) parcalar.push('RİSK: ' + d.durum.risk_altinda.join(', '));
        rozet.textContent = parcalar.join(' | ') || 'GÜVENSİZ';
      }
    }).catch(function () { /* node henuz ayakta degil olabilir, sessizce gec */ });
  }

  bolgeleriYukle();
  alaniYukle();
  telemetriTazele();
  setInterval(telemetriTazele, 1000);
})();
</script>
</body>
</html>
"""


def main():
    rclpy.init()
    node = HaritaNode()

    sunucu = ThreadingHTTPServer(('0.0.0.0', node.port), _handler_sinifi_uret(node))
    sunucu_thread = threading.Thread(target=sunucu.serve_forever, daemon=True)
    sunucu_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        sunucu.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
