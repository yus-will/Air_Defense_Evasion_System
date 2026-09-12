# hss_kacinma

HSS (Hava Savunma Sistemi) tehdit/yasak bolge kaçınma katmanı. `takip_ws` /
`ucak_takip_ws`'teki lider-takipçi veya normal waypoint görevini
**değiştirmez** — onun yanında ayrı bir katman olarak çalışır ve "bu hedef
güvenli mi, değilse en yakın güvenli alternatif ne" sorusuna cevap üretir.

```text
takip_ws / ucak_takip_ws   -->  "nereye uçayım?"
hss_kacinma                -->  "orası güvenli mi? değilse alternatif ne?"
```

## Paket içeriği

```text
hss_kacinma/
├── hss_bolge.py          Bölge veri modeli + geometri (içinde mi / rota kesişiyor mu / mesafe)
├── hss_kacinma_node.py   Çekirdek düğüm: bölgeleri okur, ihlal/risk tespit eder, durumu yayınlar
├── hss_ui_koprusu.py     UI/GCS geliştiricisi için durumu dışa açan köprü
config/hss_bolgeleri.json HSS bölge tanımları (merkez, yarıçap, güvenlik payı, aktif/pasif)
launch/hss_kacinma.launch.py
```

## İki düğüm neden ayrı

- **hss_kacinma_node** — emniyet kritik. takip sistemiyle birlikte, ROS
  içinde çalışır. UI/dış dünya olmasa da çalışmaya devam etmeli.
- **hss_ui_koprusu** — sadece görüntüleme/entegrasyon amaçlı. UI'ı yazan
  kişiye teslim edilecek arayüz burada; ROS'a hiç dokunmadan bu düğümün
  ürettiği veriyi (HTTP/WebSocket — yöntem henüz seçilmedi) tüketecek.

Bu ayrım sayesinde UI tarafı çökse/değişse bile kaçınma mantığı etkilenmez.

## Henüz kararlaştırılmamış (bilerek boş bırakıldı)

1. **Kaçınma algoritması** (`hss_kacinma_node._guvenli_hedef_hesapla`) —
   teğet etrafından dolanma / potansiyel alan / kısa menzilli yeniden
   planlama gibi adaylar var, seçim yapılmadı.
2. **takip_ws entegrasyon noktası** — önerilen güvenli hedefin
   `uav_takip_node`'a nasıl ulaşacağı (parametre/topic dinletme mi,
   yoksa ayrı bir setpoint yolu mu).
3. **UI dışa-aktarım yöntemi** (`hss_ui_koprusu`) — HTTP mi WebSocket mi
   rosbridge mi.

Bu üçü mimari karar (CLAUDE.md kural 38) — kod içine varsayım olarak
gömülmedi, konuşulup netleşince ilgili `TODO` işaretli yerlere eklenecek.

## Build

```bash
cd ~/hss_ws
colcon build --symlink-install
source install/setup.bash
```

## Çalıştırma (taslak)

```bash
ros2 launch hss_kacinma hss_kacinma.launch.py \
    own_navsat_topic:=uav1/mavros/global_position/global
```
