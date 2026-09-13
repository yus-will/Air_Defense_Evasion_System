# hss_kacinma

HSS (Hava Savunma Sistemi) tehdit/yasak bölge kaçınma katmanı. `takip_ws` /
`ucak_takip_ws`'teki lider-takipçi veya normal waypoint görevini
**değiştirmez** — onun yanında ayrı bir katman olarak çalışır ve "bu hedef
güvenli mi, değilse en yakın güvenli alternatif ne" sorusuna cevap üretir.

```text
takip_ws / ucak_takip_ws   -->  "nereye uçayım?"
hss_kacinma                -->  "orası güvenli mi? değilse alternatif ne?"
```

## Algoritma: Theta* + histerezis

Kullanıcıyla konuşulup netleşen karar (bkz. `hss_theta_star.py` docstring'i):
**ızgara tabanlı Theta*** (any-angle, görüş hattı kısayollu A*). A*'ın
ürettiği gereksiz zikzaklardan kaçınıp sabit kanadın gerçekten uçabileceği,
az köşeli bir rota üretir.

Buna ek olarak **histerezis**: simetrik bir engelde sağdan/soldan dolanma eşit
maliyette olabilir; her turu sıfırdan planlayan bir sistem bu durumda küçük
bir sayısal farkla taraf değiştirip uçağı savurabilir (interaktif bir demoda
gerçekten gözlemlendi). Çözüm: aramaya "bir önceki turun rotasından ne kadar
uzak" diye küçük bir maliyet cezası ekleniyor — bu güvenliği hiç etkilemez
(engel kontrolü mutlak kalır), sadece açık/güvenli seçenekler arasında
kararlılık sağlar. Açma/kapama: `histerezis_aktif` parametresi.

## İki çalışma modu, TEK algoritma

`hedef_navsat_topic` parametresine göre otomatik seçilir:

- **DÜZ KAÇINMA** — normal waypoint görevinde, sabit bir hedefe
  (`duz_hedef_lat`/`duz_hedef_lon`) giderken HSS'lerden kaçınılır.
  `hedef_navsat_topic` boşken aktif.
- **TAKİP KAÇINMA** — `hedef_navsat_topic` doluysa, takip düğümünün
  (HSS'den habersiz) hesapladığı sürekli hareket eden yuva/trail-slot
  noktasına giderken kaçınılır.

İkisi de aynı `_replan_tick` mantığını kullanır, tek fark hedefin nereden
geldiği (bkz. `_hedef_belirle`).

## Tek setpoint mantığı

Uçağa tüm hesaplanan rota değil, rotanın üzerinde "1 replan turu boyunca kaç
metre yol alacaksak o kadar ileri"deki **TEK nokta** gönderilir
(`seyir_hizi_mps / replan_hz`). ArduPilot'un kendi navigasyonu o tek noktaya
uçar; bir sonraki turda konum güncellenip rota yeniden hesaplanır — aynen
`uav_takip_node`'un yavaş döngü (1 Hz lider verisi) + hızlı döngü (10 Hz
attitude) ayrımındaki felsefe.

## Paket içeriği

```text
hss_kacinma/
├── hss_bolge.py            Bölge veri modeli + geometri + lat/lon <-> yerel metre dönüşümü
├── hss_theta_star.py       Theta* + histerezis (ROS'suz, saf Python -- ayrı test edilebilir)
├── hss_kacinma_node.py     Çekirdek düğüm: durum yayını + Theta* replan + tek-setpoint yayını
├── hss_ui_koprusu.py       UI/GCS geliştiricisi için durumu dışa açan köprü
├── hss_bolge_duzenleyici.py  HSS bölgelerini yönetmek için sade Tkinter arayüzü
├── hss_harita_sunucusu.py  Harita (Leaflet/OSM) üzerinde bölge koyma + canlı uçak konumu
config/hss_bolgeleri.json   HSS bölge tanımları (merkez, yarıçap, güvenlik payı, aktif/pasif)
launch/hss_kacinma.launch.py
test/test_hss_theta_star.py       Algoritmanın birim testleri (engelden kaçınma + histerezis + alan sınırı kanıtı)
test/test_bolge_yeniden_yukleme.py  Canlı yeniden yükleme + bozuk/silinmiş dosyada bölgelerin korunması
test/test_yarisma_alani.py        Alan sınırı: yükleme, canlı yeniden yükleme, alan-dışı durum tespiti
```

## HSS bölgelerini yönetme

```bash
ros2 run hss_kacinma hss_bolge_duzenleyici
```

Liste + form tabanlı sade bir araç: bölge ekle/güncelle/sil, tek tuşla
aktif/pasif yap, Kaydet ile `hss_bolgeleri.json`'a yaz.

Harita üzerinde tıklayarak bölge koymak ve uçakların canlı konumunu
görmek için:

```bash
ros2 run hss_kacinma hss_harita     # tarayıcıda http://localhost:8765
```

### Canlı yeniden yükleme

`hss_kacinma_node` bölge dosyasını **çalışırken izliyor**
(`bolge_yenileme_hz`, varsayılan 2 Hz): iki arayüzden herhangi biriyle
kaydedilen bir değişiklik saniyeler içinde kendiliğinden etkili olur,
**düğümü yeniden başlatmak gerekmez**. Yeniden başlatmak zaten en kötü
anda — tam bölgelerin değiştiği anda — uçağı kaçınmasız bırakırdı.

Emniyet davranışı, sırasıyla önemli olanlar:

| Durum | Ne oluyor |
|---|---|
| Dosya kaydedildi | Atomik yazım (`bolge_dosyasi_yaz`: geçici dosya + `os.replace`), düğüm asla yarım dosya okuyamaz |
| Bölge seti değişti | Yeni liste alınır, histerezis referansı sıfırlanır (eski rota eski engel setine göreydi) |
| Dosyaya dokunuldu ama içerik aynı | Hiçbir şey yapılmaz — kararlılık boşuna bozulmaz |
| Dosya bozuk / JSON hatalı | **Mevcut bölgeler korunur**, hata bir kez loglanır, her turda tekrar denenir |
| Dosya silindi | **Mevcut bölgeler korunur** — bir dosya hatası asla kaçınmayı kapatmaz |
| Yarıçap/koordinat NaN veya negatif | Yükleme reddedilir (planlayıcıyı sessizce bozardı), eski liste korunur |

İzlemeyi tamamen kapatmak için `-p bolge_yenileme_hz:=0.0`.

### Yarışma alanı sınırı (gerçek bir kısıt — HSS bölgeleriyle AYNI aramada)

Haritada, sağ panelde "Yarışma alanı sınırı" bölümünden **Çizmeye
Başla** ile haritaya tıklayarak sınır köşeleri eklenir, **Bitir** ile
poligon kapatılır. Kaydet ile aynı anda hem bölgeler hem bu sınır
kaydedilir (ayrı bir `yarisma_alani.json` dosyasına, `-p
alan_dosyasi:=...` ile yol değiştirilebilir) — **canlı yeniden
yükleme** de HSS bölgeleriyle birebir aynı (`bolge_yenileme_hz`,
atomik yazım, bozuk/silinen dosyada ESKI sınırın korunması).

**Ayrı bir katman DEĞİL:** alanın DIŞI, `theta_star_rota`'nın Theta*
aramasında HSS bölgeleriyle **aynı maliyette bir "engel"** olarak
değerlendirilir (bkz. `hss_theta_star.py`, `sinir_koseleri`). Bu,
işlem gücü acısından neredeyse bedavadır -- izgara zaten (baslangic +
hedef + aktif bolgeler etrafinda) yerel kuruluyor, sinir kontrolu
hucre basina bir nokta-poligon testi eklemekten ibaret. Hedef alanin
disindaysa en yakin kenara projekte edilir; ucagin kendisi alanin
disina cikarsa (`kacis_modu`) gorev hedefi birakilip alana geri donusa
rota cikarilir -- HSS bolgesi ihlaliyle BIREBIR ayni mekanizma.
`hss_kacinma/durum`'da `alan_disinda` alani bu durumu ayrica bildirir.

## Neden düğümler ayrı

- **hss_kacinma_node** — emniyet kritik. takip sistemiyle birlikte, ROS
  içinde çalışır. UI/dış dünya olmasa da çalışmaya devam etmeli.
- **hss_ui_koprusu** — sadece görüntüleme/entegrasyon amaçlı. UI'ı yazan
  kişiye teslim edilecek arayüz burada; ROS'a hiç dokunmadan bu düğümün
  ürettiği veriyi (HTTP/WebSocket — yöntem henüz seçilmedi) tüketecek.
- **hss_bolge_duzenleyici** — operatör aracı, ROS düğümü bile değil (sadece
  JSON dosyasını düzenler). Diğer ikisinden tamamen bağımsız çalışır.

## Henüz kararlaştırılmamış

1. **UI dışa-aktarım yöntemi** (`hss_ui_koprusu`) — HTTP mi WebSocket mi
   rosbridge mi. (`hss_harita` kendi ihtiyacını stdlib `http.server` ile
   çözdü; ayrı bir GCS köprüsü için karar hâlâ açık.)

Bunlar mimari karar (CLAUDE.md kural 38) — konuşulup netleşince ilgili
`TODO` işaretli yerlere eklenecek.

## Build + test

```bash
cd ~/hss_ws
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select hss_kacinma
```

`test_hss_theta_star` testleri (engelsizde düz çizgi, tek engelden kaçınma,
histerezis'in gerçekten tarafı koruduğu, aynı hücreye düşme kenar durumu)
ROS gerekmeden de çalışır:

```bash
cd src/hss_kacinma && PYTHONPATH=. python3 -m pytest test/test_hss_theta_star.py -v
```

## Çalıştırma

```bash
# DUZ KACINMA (sabit hedef)
ros2 launch hss_kacinma hss_kacinma.launch.py \
    own_navsat_topic:=uav1/mavros/global_position/global \
    duz_hedef_lat:=<enlem> duz_hedef_lon:=<boylam>

# TAKIP KACINMA (takip dugumunun hedefini dinler)
ros2 launch hss_kacinma hss_kacinma.launch.py \
    own_navsat_topic:=uav1/mavros/global_position/global \
    hedef_navsat_topic:=uav_takip/predicted_waypoint
```
