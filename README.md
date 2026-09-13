# hss_ws — HSS Kaçınma Katmanı

[🇹🇷 Türkçe](README.md) | [🇬🇧 English](README.en.md)

`hss_ws`, Alaz İHA projesinin **HSS (Hava Savunma Sistemi) kaçınma** alt
sistemini içeren ROS 2 çalışma alanıdır (workspace). Yarışma sırasında sahada
tehdit/yasak bölgeler aktif edilebilir; uçak görevine (normal waypoint
navigasyonu veya `takip_ws` / `ucak_takip_ws`'teki lider-takipçi davranışı)
devam ederken bu bölgelerden kaçınmak zorundadır.

Bu çalışma alanı takip sistemini değiştirmez veya fork'lamaz. Ayrı,
**eklemeli bir katmandır**:

```text
takip_ws / ucak_takip_ws   -->  "nereye uçayım?"
hss_kacinma (hss_ws)       -->  "orası güvenli mi? değilse alternatif ne?"
```

## İçerik

Ana paket: [`src/hss_kacinma`](src/hss_kacinma/README.md)

- **hss_kacinma_node** — çekirdek kaçınma düğümü. Uçağın konumunu ve hedef
  waypoint'ini aktif HSS bölgelerine karşı kontrol eder, çakışma varsa güvenli
  bir alternatif üretir.
- **hss_ui_koprusu** — GCS/UI tarafı için bölge ve kaçınma durumunu dışa açan
  köprü düğümü.
- **hss_bolge_duzenleyici** — HSS bölgelerini yönetmek için basit bir Tkinter
  arayüzü.

Algoritma: ızgara tabanlı **Theta*** (any-angle A*) + histerezis (simetrik
engellerde taraf salınımını önlemek için). Detaylar için paket README'sine
bakın.

## Kurulum / Build

```bash
cd ~/hss_ws
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select hss_kacinma
```

## Durum

`hss_kacinma_node` ve `hss_theta_star` algoritması çalışır durumda ve test
edilmiş. `takip_ws` ile entegrasyon noktası ve UI dışa-aktarım yöntemi henüz
kararlaştırılmadı (bkz. paket README'sindeki "Henüz kararlaştırılmamış"
bölümü).
