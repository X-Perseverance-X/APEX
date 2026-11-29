# META-1 · 16 cm düz merdiven: çıkış (hazır) ve iniş (sürüyor) — 2026-11-29

Bu merdiven için simülasyonda eğitilmiş çıkış sekansı ve onu robota
oynatan Pi programı (iniş üzerinde çalışılıyor, aşağıya bak). ESP yeniden yazılmadı ve flaşlanmadı:
sekans, robotta çalışan **v57.38-box-narrow-com** firmware'inin MANUAL lab
moduna (`LEG_LAB POSE`, 24°/s, 60°/s² sınırlayıcı) Pi'den 10 Hz'de
gönderilir. Simülasyon da tam olarak bu zinciri çalıştırır:
10 Hz hedef → firmware sınırlayıcısı → servolar.

## Merdiven modeli

| | |
|---|---|
| Rıht (basamak yüksekliği) | 16 cm, 8 adet (alt zemin + 7 basamak + üst sahanlık) |
| Basamak derinliği | 26,5 cm (7 basamak) |
| Basamak burnu çıkıntısı | 1,5 cm |
| Genişlik | 115 cm; aşağı bakarken solda duvar, sağda korkuluk |
| Toplam yükseklik | 8 × 16 = **128 cm** |
| İlk burundan son buruna yatay mesafe | 7 × 26,5 = **185,5 cm** |

**Ölç ve bana yaz (önemli):** Şerit metreyle (1) ilk basamak burnundan en
üst basamak burnuna yatay mesafeyi ve (2) alt zeminden üst sahanlığa toplam
yüksekliği ölç. Sekans açık çevrimdir; robot basamakları görmez, sayarak
basar. Ölçüm 185,5 cm'den ±2 cm'den, 128 cm'den ±1,5 cm'den fazla farklıysa
sekansı ölçülen değerlerle yeniden üretmem gerekir (`flight16.py` içindeki
`StraightFlight`).

## Nasıl yürüyor

* **Çıkış (`flight16-up`)**: robot merdivene bakarak tek tek bacak kaldırır;
  her an 5 bacak yerde, gövde her bacaktan önce destek çokgeni içine kayar.
  72 bacak hamlesi, **≈18 dakika**.
* **İniş: henüz hazır değil, robotta çalıştırma.** Denenen yol geri geri
  inişti: robot çıkışı bitirdiği yöne bakar, çıkışın hamleleri ters sırada
  ve geri yönde yapılır, pozlar iniş için ayrıca eğitilir. Yüzü aşağı dönük
  inişi ise kütle merkezi öne kaydığı için baştan eledim; ağırlığı hep
  öndeki, aşağıdaki bacaklara bindiriyor. Geri inişin ilk eğitimleri
  görmediği robotlarda 5/6 başarılı göründü, ama o sekanslarda robot
  birkaç hamlede bacak gövdesini (tibia) basamak burnuna 20–30 N ile
  yaslıyordu. Bu kural eklenince geri iniş eğitimde tutmadı: 6 robottan
  3'ü yolda kaldı. Çözüm, inişi çıkışın tersinden değil, kendi planıyla
  planlamak (aşağıdaki "Sıradaki iş").

## Eğitim (simülasyon) ve sonuçları

`robot_learning/tools/flight16_train.py`. Plan hangi bacağın nereye
basacağını sabitler; eğitim her hamlede bacak havadayken tutulacak gövde
pozunu simülasyonla seçer. Aynı anda 6 farklı robot aynı sekansı oynar:

* kütle merkezi gövde ortasının 0–5 cm önünde (robotlara yayılmış),
* pil gerilimi yük altında 7,0–8,2 V (robotlara yayılmış), sürtünme
  0,55–1,0 (mermer dahil), gövde kütlesi ±%10, her servo %85–100 güç,
  basamak başına ±4 mm yükseklik/derinlik hatası, başlangıçta ±2 cm, ±2°.

Bir hamle şu koşullarda kabul edilir: hiçbir robot planlanan eğimden 5°'den
fazla sapmıyor, gövde basamağa değmiyor, hamle sonunda altı ayak yerde,
tabandan başka hiçbir bacak parçası basamağa 3 N'dan fazla yük vermiyor
(kaval kemiğine yaslanma yok), iki bacak birbirine 12 N'dan fazla
bastırmıyor ve hiçbir eklem firmware'in 5–175° sınırına 3,5°'den fazla
yaklaşmıyor. Koşullar sağlanmazsa robotlar geri sarılır, sıradaki aday poz
ve gerekirse yerel arama (gövde x/z/eğim/y) denenir. Sonra sekans baştan,
eğitimde hiç kullanılmamış robotlarla doğrulanır.

**Çıkış sonuçları (`flight16-up`, 17,6 dk):**

| | |
|---|---|
| Eğitim | 72 hamle; 16'sı kabul ölçütünün hepsini sağlayamadı (çoğu yalnız ~10 N hafif bacak/kaval teması), hiçbir eğitim robotu düşmedi veya elenmedi |
| Doğrulama (eğitimde hiç kullanılmamış 18 robot) | **18/18 başarılı, 0 düşme**; en büyük eğim sapması 8,5° (durdurma sınırı 12°) |
| Bu en büyük sapma | kütle merkezi 4,4–4,8 cm önde ve pil 7,4 V iken |
| Kaval kemiği (tibia) teması | en fazla ~10 N, kısa süreli (önceki sürümde 55 N idi) |
| Bacakların birbirine teması | yan yana bacakların femur gövdeleri bazı hamlelerde en fazla ~12 N ile değiyor; robotta sürtünme sesi olursa söyle |
| Komutlar | firmware IK'sıyla 0,00° fark; 5–175° sınırına en az 3° pay; kare başına en fazla 2,25° |

Videoda (`flight16-up.mp4`) sol arka bacağın her basamakta bir kez havada
~6 sn beklemesi bilerek yapılıyor: o adımda bacak kalkarken gövde
kaymadan iniş noktasına uzanamıyor, gövde kayarken ayak havada durur.

## Kütle merkezini ölç (süpürge sapı testi, 2 dakika)

Sekans kütle merkezi gövde ortasının **0–5 cm önündeyken** eğitildi.
1. Robotu aç, STAND pozuna getir (servolar pozu tutsun).
2. Masaya bir süpürge sapı (yuvarlak çubuk) robotun boyuna dik koy.
3. Robotu karnı çubuğun üstüne gelecek şekilde kaldırıp koy (bacaklar havada
   STAND pozunda kalsın); dengede durana kadar ileri geri kaydır.
4. Çubuğun temas çizgisi ile gövde ortası (ön ve arka coxa eksenlerinin tam
   ortası, yani orta bacakların coxa ekseni) arasındaki mesafeyi ölç.
   Çubuk ortanın önündeyse değer pozitiftir.
5. Bu değeri oynatıcıya `--com-cm` ile ver. 5 cm'den büyükse başlatma; bana
   yaz (pili arkaya almak gibi bir çözüm ararız).

## Başlangıç işaretleri

* **Çıkış:** robot merdivene dik, genişlikte ortada (duvardan ve korkuluktan
  ≈57 cm). **Ön iki ayağın yuvarlak tabanının ortası, ilk basamağın burun
  kenarının 4,0 cm gerisinde** (tabanın önü burundan ≈2,2 cm geride).
  Yere bant ile çizgi çek.
* **Bitiş:** çıkış bitince robot üst sahanlıkta STAND'de durur; arka
  ayakların taban ortası en üst basamak burnundan ≈4,7 cm içeride olur.
  İniş hazır olana kadar robotu elle indir (servo gücünü kapatıp taşı).

## Bilgisayarda eğitimi canlı izle

Proje klasöründe (PowerShell):

```powershell
$py = '.\.runtime\sim-rl-env\Scripts\python.exe'
& $py robot_learning\tools\flight16_train.py --variant up --workers 6 --validate 6
```

İkinci bir PowerShell penceresinde (eğitim çalışırken):

```powershell
$py = '.\.runtime\sim-rl-env\Scripts\python.exe'
& $py robot_learning\tools\flight16_watch.py
```

Pencerede 6 robot yan yana merdiven çıkar; her robotun satırında o anki
hamle ve denenen aday ("aday 2/7", "arama 3/16") görünür. 1–6 / `[` `]` robot
seç, `F` takip et, `O` genel görünüm, `P` duraklat. Eğitim ≈30–40 dk sürer
(bilgisayarın çekirdek sayısına göre), ardından 6 doğrulama tırmanışı
gelir. Sonuçlar `robot_learning/runs/flight16/` altında. Yalnız doğrulamayı
izlemek için:
`& $py robot_learning\tools\flight16_train.py --variant up --validate-only --validate 12`.
`--variant back` deneysel; eğitimi izlenebilir ama çıkan sekansı robota
yükleme.

Kendi eğittiğin sekansı robota aktarılabilir biçime çevir (gerekmez,
`deploy\stairs\flight16-up.json` benim eğittiğim hazır sekans):

```powershell
& $py robot_learning\tools\flight16_export.py robot_learning\runs\flight16\sequence-up.json deploy\stairs\flight16-up.json
```

## Pi'ye yükle

Proje klasöründe (PowerShell), Pi şifresini soracak:

```powershell
powershell -ExecutionPolicy Bypass -File tools\deploy_stairs.ps1
```

Sonda `STAIRS_INSTALLED` yazmalı. Robot hiç hareket etmez.

## Robotta çalıştır

Pi'ye bağlan: `ssh perseverance@apex.local`. Pil dolu (≥ 7,8 V önerilir;
oynatıcı 7,2 V altında başlamaz, 6,8 V altında durur), robot başlangıç
işaretinde STAND'de, yanında biri. **Servo gücü açık olmalı.**

Çıkış (tek blok):

```bash
cd /opt/apex/stairs && sudo systemctl stop apex-command-center apex-ps3-gateway && \
python3 apex_stair_sequence_player.py flight16-up.json --check && \
python3 apex_stair_sequence_player.py flight16-up.json --play --com-cm 3.0 ; \
sudo systemctl start apex-command-center
```

`--com-cm` değerini ölçtüğünle değiştir. Başlatmadan önce `YUKARI` yazman
istenir.

**Durdurma:** `Ctrl+C`. Oynatıcı komut göndermeyi keser; ESP son pozu
MANUAL modda tutar (MANUAL'de zaman aşımı yok). Eğim 12°'yi aşarsa, pil
6,8 V'un altına düşerse, mod/çıkış/telemetri bozulursa da aynısı olur.
**Merdivendeyken IDLE/STAND gönderme** (IDLE bacakları STAND'e yürütür,
basamakta robotu düşürür). Robotu elle tut, servo gücünü kapat, merdivenden
al. Kaldığı yerden devam: oynatıcı durduğu kareyi yazar;
`--start-frame <kare>` ile sürdürülebilir (robot aynı pozdaysa).

Sekans bitince robot üst sahanlıkta STAND pozunda kalır; gövde düzse
oynatıcı `MODE 0` (IDLE) gönderir.

## Sıradaki iş: iniş

1. İnişi çıkışın tersinden değil, kendi planıyla planlamak. Planlayıcı
   (`flight16_plan.py`) geri geri inişi doğrudan arayacak; arka (aşağıdaki)
   ayaklar basamak burnundan uzak tutulacak, tibia payı korunacak.
2. Kütle merkezini ölçmen (yukarıdaki süpürge sapı testi) çok yardımcı olur:
   0–5 cm yerine ölçülen değer ±1 cm için eğitmek inişi kolaylaştırır.
3. Merdiven ölçülerini doğrula (toplam yükseklik 128 cm, ilk burundan son
   buruna 185,5 cm).

## Ne test edildi, ne edilmedi

* Simülasyonda test edildi (yalnız çıkış): yukarıdaki sonuçlar; açısal komut eşlemesi
  firmware IK'sının portuyla her karede (eşlenebilen bacaklarda 0,00°
  fark); komutlar 5–175° kıskacının en az 3° içinde; kare başına en fazla
  2,25° (MANUAL sınırı 2,4°).
* Oynatıcı sahte bir USB köprüsüne karşı test edildi (ön kontrol, yalnız
  değişen bacakları gönderme, eğim ve düşük pil durdurması, IMU eğim işareti
  öğrenme).
* **Robotta henüz denenmedi.** Gerçek servo torku, ayak tabanı sürtünmesi ve
  basamakların gerçek ölçüsü simülasyondan farklı olabilir. İlk denemede
  yalnız ilk birkaç hamleyi izle; robotun yanında dur, düşerse tut.
