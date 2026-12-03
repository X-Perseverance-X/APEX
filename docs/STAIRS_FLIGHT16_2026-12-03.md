# META-1 · 16 cm merdiven, switch'li ayaklarla — 2026-12-03

Önceki çalışma: `STAIRS_FLIGHT16_2026-11-29.md`. 30 Kasım'da gerçek ayakla (CAD tibia ucu)
eğitim 12. adımda takılmıştı. Bu belge, 2 Aralık'ta takılan switch'li ayaklar eklendikten
sonraki durumu anlatıyor. **Robotta henüz denenmedi.**

## Simülasyona eklenen ayak (`robot_learning/src/apex_rl/flight16.py`, `FOOT_SWITCHCAP`)

| | |
|---|---|
| Pabuç | Ø32 × 32 mm silindir (silikon sandalye pabucu, Ø29 adaptör üstünde). Tabanı uç deliğinin 61 mm ötesinde. |
| Gövde kutusu | 47,2 × 25,6 × 24 mm (kapak dahil) + Ø20 kılavuz. Bacak çarpışmasına dahil, taban sayılmıyor. |
| Kütle | Bacak başına +37 g (gövde, kapak, piston, yaylar, switch) ve +18 g (adaptör + pabuç). Robot toplamda +0,21 kg. |
| Switch | Piston ekseni boyunca 1,8 N'da kapanır, 1,0 N'un altında açılır. |
| Bacak boyu | IK ayak noktası pabuç merkezi: tibia 168,4 → 212,9 mm (pabuç tabanına kadar 228,9 mm). STAND'de gövde 5,3 cm daha yüksek. |
| Yana kaçıklık | Pabuç, bacak düzleminden 7,6 mm yana kaçık (iki plakanın arasının ortası). IK artık bunu hesaba katıyor (`LegGeometry.lateral`). Önceden coxa açısı STAND'de 2,9° yanlış çıkıyordu. |

Eski ayak modeli `FlightEnv(..., foot=FOOT_CADTIP)` ile hâlâ çalışıyor (eski kayıtlar için).

## Sonuçlar (yalnız simülasyon, çıkış)

* **Planlayıcı:** Yayılmış yürüyüş (çiftler ardışık basamaklarda) bulundu. Önceden
  bulunamıyordu ve her basamakta altı ayağın toplanması gerekiyordu. Kütle merkezinin
  0–5 cm aralığının tamamı için plan var (önceden yalnız 2–4 cm).
  `plans/flight16-plan-up.json`: 132 bacak hamlesi.
* **Eğitimsiz açık çevrim** (IK düzeltmesinden önceki plan): nominal robot 8 basamağı
  çıktı, rastgele robotlarda 4'te 3 başarılı. Düşen robotun kütle merkezi 5,45 cm idi,
  aralığın dışında.
* **Eğitilmiş sekanslar.** Eğitimde kullanılmamış aynı 12 robotla doğrulandı; kütle merkezi
  0–5 cm'ye yayıldı, pil 6,9–8,2 V, sürtünme 0,55–1,0, basamak hataları ±4 mm:

| Sekans | Hamle / süre | Başarılı | Düşme | Eğim sınırında (12°) duran |
|---|---|---|---|---|
| 1 (IK düzeltmesi öncesi plan) | 106 / 20,2 dk | **8/12** | 0 | 4 (kütle merkezi 0,2 / 1,0 / 1,5 / 3,1 cm) |
| 2 (düzeltilmiş IK, güncel plan) | 132 / 21,6 dk | **7/12** | 0 | 5 |

  Hiçbir robot düşmedi; başarısızlıkların hepsi oynatıcının 12° eğim bekçisinde duruyor.
  Kalan zorluk düşük kütle merkezi (0–1,5 cm) ve kaygan mermer: robot gövde kayarken
  basamakta birkaç cm geri kayabiliyor.
* Video: `robot_learning/runs/flight16_switchfoot/flight16-up-switchfoot.mp4`
  (sekans 1, kütle merkezi 3 cm, 12× hızlı).

## Switch'ler nasıl kullanılıyor

1. **STAND ön kontrolü:** Oynatıcı, başlamadan önce altı switch'in de kapalı olmasını
   istiyor. Bu, kablo ve bağlantı testi de oluyor.
2. **Basamak bekçisi** (`apex_stair_sequence_player.py`, `SwitchGuard`; simülasyonda
   aynı kural `flight_sequence.SwitchGuard`): Kalkan her bacak indikten sonra switch'ini
   en az bir kez kapatmalı. Her gövde kaymasının sonunda bu kontrol ediliyor. Kapatmayan
   ayak basamağı ıskalamış ya da kaymış olabilir.
   * Simülasyonda başarısız tırmanışlarda bekçi, düşmeden önce uyarıyor.
   * Ama başarılı tırmanışlarda da hafif yüklü bir ayak (basamakta duran ama 1,8 N
     altında kalan) uyarı veriyor.
   * Bu yüzden varsayılan davranış **uyarı yazmak**. `--contacts-stop` verilirse oynatıcı
     durur. Gerçek robotta uyarılar seyrekse `--contacts-stop` ile koşturmak doğru olur.
3. **"Temas olunca dur" iniş denendi, kullanılmıyor.** Ayak, basamak burnuna veya rıhta
   yandan sürtününce de tetikleniyor ve havada kalıyor; sonuç açık çevrimden kötü çıktı
   (0/5). Kod duruyor (`SequenceParams.probe_m`, varsayılan 0) ama kapalı.

## Robotta denemeden önce (sırayla)

1. **Kütle merkezini ölç** (süpürge sapı testi, `STAIRS_FLIGHT16_2026-11-29.md`). Sekans
   ölçülen değer ±1 cm için yeniden eğitilince sonuç belirgin şekilde iyileşir.
2. **Sürtünme testi:** Adaptörlü bir pabucu, üstüne ~100 g ağırlık koyup mermer bir
   plakaya koy. Plakanın bir kenarını yavaşça kaldır ve pabucun kaymaya başladığı açıyı
   telefonun eğim ölçeriyle oku. Sürtünme = tan(açı); ör. 35° → 0,70. Simülasyon 0,55–1,0
   aralığını kullanıyor; gerçek değer bunun neresinde, bana yaz.
3. **Kendi bilgisayarında, ölçtüğün kütle merkeziyle eğit ve canlı izle.** Proje klasöründe
   PowerShell'de çalıştır. `--com-range` ölçtüğün değerin ±1 cm'si, metre cinsinden
   (aşağıdaki örnek 3 cm için):

   ```powershell
   $py = '.\.runtime\sim-rl-env\Scripts\python.exe'
   & $py robot_learning\tools\flight16_train.py --variant up --workers 6 --validate 6 --com-range 0.02 0.04
   ```

   İkinci pencerede izlemek için:

   ```powershell
   & $py robot_learning\tools\flight16_watch.py
   ```

   Bittiğinde robota aktarılacak biçime çevir:

   ```powershell
   & $py robot_learning\tools\flight16_export.py robot_learning\runs\flight16\sequence-up.json deploy\stairs\flight16-up.json
   ```

4. **Pi'ye yükle ve robotta yalnızca ilk birkaç hamleyi izle.** Komutlar
   `STAIRS_FLIGHT16_2026-11-29.md`'deki gibi. Başlangıç işareti: ön ayakların pabuç ortası,
   ilk basamak burnunun 7 cm gerisinde. `--com-cm` ile ölçtüğün değeri ver.

`deploy/stairs/candidate/flight16-up-switchfoot.json`, sekans 1'in robota aktarılacak
biçimi (kütle merkezi 0–5 cm için eğitildi, simülasyonda 8/12). `deploy_stairs.ps1` bunu
yüklemez; yalnız `deploy/stairs/flight16-up.json`'u yükler. Bilerek kopyalamadıkça
robota gitmez.

## Kod değişiklikleri

* `flight16.py`: `FOOT_SWITCHCAP` ayak modeli (varsayılan), gövde kutusu ve kılavuz
  çarpışması, `foot_axial_force` / `foot_switches`, kavisli profillere gövde kutusu.
* `ascent_planner.py`: `LegGeometry.lateral` (ayağın bacak düzleminden yana kaçıklığı).
* `flight_sequence.py`: `SwitchGuard`; deneysel switch'le iniş (`Touchdown`, kapalı).
* `flight16_train.py`: `--runs` çıktı klasörü; robot modeli etiketi
  `meta1-switchfoot-bowedlinks-2026-12-03`.
* `flight16_plan.py`, `flight16_sequence.py`: yeni ayak izi, `--plan` / `--probe`.
* `apex_stair_sequence_player.py`: yalnız yeni model etiketli sekansları kabul ediyor;
  STAND ön kontrolünde switch'ler ve basamak bekçisi (`--contacts-stop`, `--no-contacts`).
* Testler: `test_switch_feet`, oynatıcı bekçi testleri.
