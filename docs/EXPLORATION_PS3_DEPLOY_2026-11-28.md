# PS3 kumanda + LiDAR otonom keşif — kurulum, doğrulama, geri alma (2026-11-28)

Robot firmware'i: `v57.38-box-narrow-com` (ESP'ye dokunulmadı).
Robot kopyası GitHub'dan ileride olabilir. Bu yüzden keşif değişiklikleri robotta
**patch** olarak uygulanır. Önce dry-run yapılır; bir hunk bile uymazsa hiçbir dosya değişmez.

## 1. PS3 gateway (`tools/apex_ps3_gateway.py`)

- Temel, `.github-handshake` içindeki gürültü korumalı sürümdür. Okuma joydev/`js0` ile değil, evdev ile yapılır.
- Aygıt, isim ve yeteneklerle bulunur: L1, Çarpı, ABS_X ve ABS_Y olmalıdır. Tuşlar sabit indeksle değil, evdev kodlarıyla okunur.
- Açılıştaki tuş ve eksen durumu yalnızca anlık görüntü olarak alınır. Hareket şu koşullarla başlar:
  - 0,5 sn boyunca L1 ve Çarpı bırakılmış, çubuklar ortada olmalı;
  - ardından **yeni** bir L1 basma olayı gelmeli.
- Şu durumlarda hareket durur:
  - L1 bırakılırsa, Çarpı'ya veya PS/Daire'ye basılırsa;
  - aygıt koparsa, SYN_DROPPED gelirse veya eksen aralık dışına çıkarsa;
  - 1 sn içinde 8'den fazla eksen sıçraması olursa;
  - Motion Sensors akışı 0,5 sn susarsa;
  - köprü (bridge) bir komutu reddederse.
- SELECT+START yalnızca loga yazılır. Wi-Fi'ya veya hotspot'a dokunmaz; `network_toggle` kaldırıldı.
- L2/R2 tetikleri ve sağ çubuğun Y ekseni dönüş üretmez.
- Test sınırları:
  - `APEX_PS3_TEST_MOVE_S` her L1 basışında hareketi bu süreyle sınırlar.
  - `APEX_PS3_MAX_SPEED` hızı sınırlar; en fazla 0,35 olabilir.
- L1 basışı, HUD'a `/api/navigation/explore stop` gönderir (operatör müdahalesi).

Doğrulama sırası:
1. `tools/ps3_evtest_capture.sh bt|usb` ile ham giriş ölçülür (servis kapalıyken).
2. `apex_stage_deploy.sh ps3` çalıştırılır. Gateway'i değiştirir ama servisi **kapalı** bırakır.
3. Servo gücü kapalıyken `--dry-run` yapılır.
4. Robot platformdayken tek ve kısa bir hareket denenir:
   `APEX_PS3_TEST_MOVE_S=1.0 APEX_PS3_MAX_SPEED=0.10`.
5. Ancak bundan sonra servis etkinleştirilir: `systemctl enable --now apex-ps3-gateway`.

## 2. LiDAR otonom keşif

### Dosyalar
| Dosya | Değişiklik |
|---|---|
| `mapping_v2/exploration.py` (yeni) | Sınır (frontier) bulma, kümeleme, sınırlı Dijkstra ile ulaşılabilir hedef seçimi |
| `mapping_v2/planner.py` | `plan_route(allow_unknown=False, unknown_clearance_m=…)` eklendi. Varsayılan önizleme davranışı aynı kaldı. Şişirme numpy ile yapılıyor; sonuç aynı. |
| `mapping_v2/engine.py` | Keşif durumu, `explore_next_goal`, keşif sırasında bilinmeyeni yasaklayan yeniden planlama, snapshot içinde `exploration` |
| `apex_server.py` | `POST /api/navigation/explore {action: start\|stop}`, keşif görevi, operatör müdahalesiyle durma |
| `navigation_console.html` | OTONOM KEŞİF kartı (Başlat/Durdur, durum), haritada aday ve denenmiş hedefler |
| `tools/explore_replay.py` (yeni) | Kayıtlı taramalarda veya `.npz` haritada hareketsiz doğrulama |
| `tests/test_exploration.py` (yeni) | Birim, sanal 3 odalı daire kapalı çevrim ve API koruma testleri |

### Hedef seçimi
- **Sınır hücresi:** LiDAR'ın serbest ölçtüğü ve 4-komşusu hiç gözlenmemiş bir hücre.
  - Sınır hücreleri 8-bağlantılı kümelere ayrılır; en küçük küme 6 hücredir.
  - Harita kenarından 0,5 m içerideki hücreler sayılmaz.
- **Geçilebilir alan:** yalnızca bilinen serbest hücreler.
  - Engeller 0,38 m ayak izi kadar şişirilir.
  - Bilinmeyen veya belirsiz hücreler 0,15 m güvenlik payıyla birlikte yasak bölgedir.
- **Hedef:** sınıra en fazla 0,6 m uzaklıkta, robottan ulaşılabilir bir serbest hücre.
  - Yol uzunluğu 0,3 m ile `NAV_EXPLORE_MAX_PATH_M` arasında olmalı. Bu değer, varsayılan ayarlarda yürütücünün 120 sn süre bütçesinden hesaplanır ve ≈3,1 m'dir.
  - Puan = yol + 0,5 × sınıra mesafe − küme büyüklüğü bonusu.
  - Daha önce denenmiş bir hedefin 0,35 m yakınındaki hedefler atlanır.
- Rota A* ile `allow_unknown=False` kullanılarak planlanır. Bacak yürürken de canlı yeniden planlama bilinmeyeni yasaklar.

### Döngü
1. Hazır olma beklenir: taze LiDAR, TRACKING durumunda poz ve 1 sn'den yeni bir harita.
2. Hedef seçilir.
3. Mevcut korumalı rota yürütücüsü ile tek bir bacak yürünür.
4. 2 sn beklenir; robot ayakta durur ve harita güncellenir.
5. Sıradaki hedef seçilir.
- Sınırlar: 25 bacak, 20 dakika (`APEX_NAV_EXPLORE_*` ortam değişkenleri).
- Bitiş durumları:
  - `COMPLETE`: sınır kalmadı.
  - `NO_REACHABLE`: sınır var ama güvenli erişim dışında (mobilya içi, dar geçit).
  - `LIMIT`: bacak veya süre sınırı doldu.

### Durma koşulları
| Koşul | Nerede |
|---|---|
| LiDAR veya poz bayat (≥0,3 sn güvenilmez poz, eski tarama, 35'ten az nokta) | yürütücü + bacaklar arası hazır olma kontrolü |
| Rota koridorunda 0,35 m'den yakın engel | yürütücü |
| Canlı harita hedefe bilinen serbest alandan rota üretemiyor | yürütücü (`require_live_route`) |
| 12 sn ilerleme yok / zaman aşımı | yürütücü |
| ESP failsafe: JOY 409, ya da bacak öncesi telemetride `failsafe` | yürütücü / ön kontrol. Keşif sırasında failsafe **otomatik temizlenmez**. |
| Operatör: sıfırdan farklı `/joy`, `/mode`, `/bodyIk`, `/params`, `/manual`, `/goHome`, `/leg*`, `/save*` | `_operator_proxy` |
| Operatör: yeni hedef, onay modu, temizle, haritalamayı bitir, LiDAR motorunu kapat | ilgili uç noktalar |
| PS3'te L1 basışı | gateway → `/api/navigation/explore stop` |

Sıfır değerli `/joy` (ana HUD'un 10 Hz'lik boş komutu), gimbal, lazer ve telemetri komutları müdahale sayılmaz.

## 3. Doğrulama durumu
Bulutta yapıldı:
- 16 PS3 testi.
- 48 mevcut haritalama testi.
- 17 yeni keşif testi.
- Kayıtlı veride seçim: 2026-10-07 slam_lab taramalarının ilk 300'ü ve 2026-10-11 `.npz` haritası. Rota yalnızca bilinen serbest hücrelerden geçiyor.
- Sanal dairede kapalı çevrim: kapsama %99,9; duvara en yakın merkez mesafesi 0,41 m.

Canlı **yapılmadı**:
- evtest ölçümü, gateway dry-run, tek kısa hareket;
- gözetimli tek oda keşfi.

Robotta kalibre edilmemiş odometri ve gerçek LiDAR gürültüsüyle davranış ayrıca doğrulanmalıdır.

Bilinen kısıt: 0,38 m ayak izi şişirmesi nedeniyle yaklaşık 0,85 m'den dar kapılar geçilemez. Bu durumda sonuç `NO_REACHABLE` olur.

## 4. Komutlar
Ayrıntılı tek blok komutlar bu oturumun yanıtındadır. Özet:
```
sudo bash /tmp/apex_stage/tools/apex_stage_deploy.sh explore
sudo bash /tmp/apex_stage/tools/apex_stage_deploy.sh ps3
sudo bash /tmp/apex_stage/tools/apex_stage_deploy.sh rollback /opt/apex/backups/<zaman>-explore|<zaman>-ps3-evdev
```
