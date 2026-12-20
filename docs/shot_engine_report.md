# Shot Engine (Balistik + M7 Trajectory) — Teknik Araştırma Raporu (`shot_engine_report.md`)

> **Kapsam & Metodoloji:** FTC #25577 Zağanos 2026 Aralık kalibrasyon ve turnuva verileri üzerinden hazırlanmış teknik araştırma raporu. Tüm tarih/saatler **İstanbul (TRT, UTC+3)** yerel saatindedir (Control Hub dosya adları/logcat UTC-6 = TRT−9h; `zaman_ms` gerçek Unix epoch ms'tir). **Kanıt** ve **çıkarım** her bölümde açıkça ayrılmıştır.

---

## 1. Shot Engine & M7 Fizik Modeli: Lineer İnterpolasyon Yerine Fizik Fit

### 1.1. Klasik FTC Yaklaşımı vs Zağanos M7 Fizik Motoru

| Boyut | Klasik FTC Yaklaşımı (Elle 1B Lineer İnterpolasyon Tablosu) | Zağanos M7 Fizik Motoru (`ShotTableM7` + `ShotTableGen` + `BucketShotSolver`) |
|---|---|---|
| **Veri toplama** | Her `5–10 in`'de bir robotu sabitleyip elle `(RPM, hood)` deneme-yanılma; Zağanos'un eski 5 Aralık `ShotTable.java` tablosu `23..82,1 in` arası 12 elle ölçülmüş noktaydı. | Yalnız **5–6 fizik parametresi** (`k_v(h)`, `θ_0`, `θ_slope`, `c_d`) birkaç mesafe/hood kombinasyonunda çarpma/düşme/kenar gözlemiyle fit edilir; tüm `20..110 in` aralığı buradan üretilir. |
| **Mekanik değişiklik / Hood değişimi** | Hood servo kolu kaydığında veya aralık `0.01..0.45 → 0.10..0.78` değiştiğinde **bütün tablo çöp olur**; sahadaki her mesafe baştan ölçülür. | 18 Aralık'ta hood yeniden takıldığında (`0.10..0.78`) yalnızca **8,5 dk / 27 atış** ile yeni fizik fit edildi (`c835c97`), tüm `20..110 in` 3B tablosu dakikalar içinde yenilendi. |
| **Farklı hedef yüksekliği / çapı** | Tamamen sıfırdan yeni tablo gerekir (ör. 59,6" HIVE yerine 10,24" yer kovasına atmak için eski tablo sıfır işe yarar). | Aynı kalibre fizik parametreleriyle yalnız `bucketHeightIn = 10.24`, `bucketDiameterIn = 10.24` verilerek **`BucketShotSolver`** `51×8×7` (`2.856` hücre) RK4 + SOTM tablosunu **<50 ms** içinde sıfır yeni ölçümle üretir (`RobotDesk.java:1897`). |
| **Burst dayanımı & canlı marj kaydırma** | Tek bir "giren" `(RPM, hood)` noktası saklar; burst sırasında RPM düştüğünde marjın neresinde olduğu bilinmez. | Her hücrede `[rpmMin, rpmMax, tof, entryDeg]` saklanır; canlı `physAimBias ∈ [-0.85, +0.85]` ve `m7HoodBias ∈ [-1, +1]` yeniden simülasyon yapmadan pencere içinde hedefi kaydırır. |
| **Hareketli atış (3B SOTM) & Hava Sürüklemesi** | Vakum Virtual Goal (`G - v_r·t_tof`) + 1B tablo hava sürüklemesinde Galilean değişmezliği bozulduğu için **80 in/s geri kaçışta `+6,73..+9,44 in` üstten aşırır** (`04_shot_engine.tex:125–128`). | **3B `(d, v_rad, hood)`** tablosu (`91×20×18 = 32.760` hücre, 513 KB) + `O(1)` trilineer lookup + 3B sürükleme-iptalli yanal/radyal iterasyon (`<0,5 in` dikey, `<0,2 in` yanal doğruluk — `ShotTableGen.java:1097`). |
| **Kontrol katmanı bağımlılığı** | Shooter/taret tutarsızsa tablo hatasıyla kontrol hatası birbirine karışır. | Alt katmanda **FSA_QUAD25 + `distU`** (ölü-zaman telafili flywheel) ve **Smith Predictor + DOB** (taret) deterministik olduğu için kalan her sapma doğrudan balistik modele izole edilebildi (`04_shot_engine.tex:6–36`). |

### 1.2. Fiziksel Keşifler & Model Denklemleri
- **Arka Roller Düşük-Spin Keşfi (`C_L ≈ 0`) ve `k_v(hood)` Verim Eğrisi (`analiz/2026-12-16/trajectory_sentez_20261216.md:76–80`):**
  - 4 inç Rhino teker çevre hızı: `v_wheel / RPM = 2π·2 / 60 = 0.20944 in/s/RPM`.
  - Sabit arka sürtünme plakalı tek-teker shooter'larda top yuvarlanarak çıktığı için (`ω_ball = v_exit / r_ball`) öteleme verimi `η ≈ 50%` civarında kalır ve güçlü Magnus backspin oluşur.
  - Zağanos'taki **serbest dönen arka roller** dönme enerjisi kaybını neredeyse sıfırladığı için (`C_L ≈ 0`), öteleme verimi **`η = 72,5%–76,8%`** bandına çıkar ve hood açıldıkça sıkışma sürtünmesi azaldığı için çıkış verimi `k_v(h)` hafifçe artar.
- **Karesel Aerodinamik Sürükleme (`c_d = 0.020 m⁻¹`):**
  - `2.8 in` (`0.07112 m`) çaplı top (`A = 3.973×10⁻³ m²`, `ρ = 1.225 kg/m³`, `C_D = 0.47`, `m ≈ 57 g`): `c_d = 0.5·ρ·C_D·A / m = 0.020 m⁻¹`.
  - İvme denklemleri (`ShotTableGen.java:406–409`): `a_x = -c_d |v| v_x`, `a_y = -c_d |v| v_y`, `a_z = -g - c_d |v| v_z` (`g = 9.81 m/s²`, `z_0 = 10.0 in`).
- **Eğik HIVE Ağız Düzlemi (`FieldGeom.java:61–66`):**
  - Alt kenar `mouthBottomZIn = 53.5 in`, beşgen tepe boyu `mouthApexIn = 14.0 in`, eğim `hiveTiltDeg = 30.0°` (ağız yataydan 60° eğik) → ağız merkezi `z_target = 59.562 in`, güvenli yarı açıklık `halfSpanIn = 14/2 - marginIn(2.0) = 5.0 in` (`1.4 in` top yarıçapı + `0.6 in` güvenlik payı).
- **RK4 + Kübik Hermite Ağız Kesişimi (`ShotTableGen.java:251–381`, `04_shot_engine.tex:69`):**
  - Düzlem kesişimi doğrusal yerine **kübik Hermite** köküyle çözülür: `dt = 50 ms`'de dahi lineer kesişime göre **224× daha düşük** sayısal hata (`0.0053 RPM` vs `1.188 RPM`, `~10–20 µs/yörünge`); `ShotTableGen` `dt = 20 ms` üretiminde `dt = 0.1 ms` gerçeğe karşı `< 0.0025 RPM` doğruluk şartı zorunlu tutulur (`Check 0`, `ShotTableGen.java:935`).
- **`v_0`-Uzayında Trilineer İnterpolasyon (`ShotTableM7.java:229–245`):**
  - Tablo `rpmMin`, `rpmMax`, `tof`, `entryDeg` değerlerini `float` saklar; interpolasyon sırasında 8 köşenin hızları `v_0 = k_v(h_corner)·RPM` uzayında ağırlıklandırılıp sorgu hood'unun `k_v(h)` değerine bölünerek `k_v(h)` eğriliği korunur.

### 1.3. Model Evrimi & Yarışma Parametreleri (`FIT_A` vs `FIT_A_NODKV` vs `OLD_M7`)

Model hız-çıkış formülü: `k_v(h) = kvMax - dkv · exp(-h / hTau)` (`in/s/RPM`), çıkış açısı: `θ(h) = theta0Deg + thetaSlopeDeg · h`.

| Model / Preset | Dönem & Hood Aralığı | `kvMax` | `dkv` | `hTau` | `θ_0 (°)` | `θ_slope` | `c_d (1/m)` | `k_v` & Verim `η` | Doğruluk / Kanıt |
|---|---|---:|---:|---:|---:|---:|---:|---|---|
| **Dec 16 `M4`** *(analiz)* | 16 Ara (`0.01..0.45`) | `0.15181*(1+0.1297h)` | — | — | `75.91` | `-31.35` | `0.020` | `0.1518..0.1607` (`72.5–76.7%`) | `EXACT_CLN 34/44 (%77.3)`, `rimMAE = 1.26 in` (`Mv1` %61.4'ten çıkış) |
| **`DEC16_M7`** *(ilk M7 bin)* | 17 Ara (`0.01..0.45`, `2de128a`) | `0.15730` | `0.01031` | `0.01634` | `77.34` | `-33.65` | `0.020` | `0.1517..0.1573` (`72.4–75.1%`) | 16 Ara 44 CLEAN veri üzerinde 37/44 panel, 38/44 ikili doğruluk (`fizik-denetim-20261217.md:32`) |
| **`OLD_M7`** *(yeni hood)* | 18 Ara 13:34 (`0.10..0.78`, `c835c97`) | `0.1572` | `0.0` | `0.01634` | `82.80` | `-33.65` | `0.020` | Sabit `0.1572` (`75.1%`) | 18 Ara 8,5 dk / 27 atış kalibrasyonu; kova 3-top burst sonrası `useM7Table=true` default (`98fac4f`) |
| **`FIT_A` (YARIŞMA AKTİF `.bin`)** | **19 Ara 02:27 (`0.10..0.78`, `7a3c1fb`)** | **`0.218962`** | **`0.062925`** | **`10.0`** | **`79.88`** | **`-30.03`** | **`0.020`** | **`0.1567..0.1608` (`74.8–76.8%`)** | **`HIVE 1.46 in`** (`TunaBucketTeleOp.java:87`); `m7_shot_table.bin` binary başlığı doğrulandı (`524.656 B`) |
| **`FIT_A_NODKV`** *(Bucket preset)* | 19 Ara 02:27 (`0.10..0.78`, `7a3c1fb`) | `0.159143` | `0.0` | `10.0` | `79.23` | `-27.77` | `0.020` | Sabit `0.1591` (`76.0%`) | **`Bucket 0.73 in`** (`TunaBucketTeleOp.java:87`); sabit `k_v` varyantı |

> **[KANIT — Akıllı Şema Kullanımı]:** `FIT_A`'da `hTau = 10.0` seçilerek `h ∈ [0.10, 0.78]` aralığında `exp(-h/10) ≈ 1 - h/10` doğrusal yaklaşımı elde edilmiş, böylece `m7_shot_table.bin` ikili dosya formatı değiştirilmeden pozitif hood-verim eğimi (`+2,6%`: `η = 74.8% → 76.8%`) modele gömülmüştür.

### 1.4. `hoodOpt(d)` Optimizasyonu, Yarışma Tablosu Profili & 3B SOTM Çözümü
- **Giriş Açısı & Burst Marjı Optimizasyonu (`ShotTableGen.java:581–685`):**
  - Skor fonksiyonu: `score = tol - 0.008·(entryDeg + 10)² - 0.06·max(0, entryDeg)² - 0.03·max(0, rpmMid - 1100)` (`>1950 RPM` için sert ceza).
  - En geniş RPM penceresini (`tol = (rpmMax - rpmMin)/2`) maksimize ederken giriş açısını `-10°` civarında tutar; ardından yarıçap-3 hareketli ortalama + **PAVA (Pool Adjacent Violators Algorithm) izotonik regresyon** ile kesin monoton artan `hoodOpt(d)` garantilenir (servo zıplaması sıfırlanır).
- **Aktif Yarışma Binary'si (`m7_shot_table.bin`, `FIT_A`, `91×20×18 = 32.760` hücre, `10.062` geçerli = %30,7) Durağan Kesiti (`v_rad = 0, aimBias = 0`):**

| Mesafe `d` | `hoodOpt` | `θ (°)` | `rpmMin` | `rpmMid` | `rpmMax` | Burst Marjı (`±RPM`) | `ToF (s)` | `entry (°)` |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `25 in` | `0.122` | `76.2°` | `1244` | `1303` | `1362` | `±59.2` | `0.523` | `-8.6°` |
| `35 in` | `0.309` | `70.6°` | `1272` | `1332` | `1391` | `±59.7` | `0.510` | `-2.3°` |
| `48 in` | `0.540` | `63.7°` | `1328` | `1391` | `1454` | `±63.2` | `0.498` | `+1.2°` |
| `65 in` | `0.780` | `56.5°` | `1419` | `1486` | `1553` | `±66.9` | `0.505` | `-0.2°` |
| `85 in` | `0.780` | `56.5°` | `1481` | `1532` | `1584` | `±51.7` | `0.644` | `-20.5°` |
| `110 in` | `0.780` | `56.5°` | `1597` | `1639` | `1682` | `±42.4` | `0.785` | `-33.2°` |

- **3B Sürükleme-İptalli SOTM (`ShotTableM7.java:606–767`, `Robot.shootOnMove = true` yarışmada aktif!):**
  - Robotun hedefe göre teğet hızı `v_tan` için taret önleme açısı `leadRad = asin(-v_tan / hSpeed)` seçilir (`hSpeed = k_v(h)·RPM·cos θ`); böylece topun yere göre yanal hızı `v_y(0) = hSpeed·sin(lead) + v_tan ≡ 0` olur → karesel sürükleme altında yanal sapma tam sıfırlanır (`Check 2`: `< 0.2 in`).
  - Yanal yönelmenin çaldığı radyal bileşen `v_rad_eff = v_rad + sqrt(hSpeed² - v_tan²) - hSpeed` olarak 3B tabloya beslenir ve en fazla 4 sabit-nokta iterasyonunda (`< 2 RPM` yakınsama) çözülür; mevcut hood çözümsüzse iki yönlü `0.005` hood fallback araması yapar.
  - **Önemli Güncelleme Notu:** `04_shot_engine.tex` (17 Ara) SOTM'yi "henüz konuşlandırılmadı" diye not düşmüştü; ancak 18–19 Ara git geçmişi ve `veri/qual2-match1-oncesi/zaganos/tunable.json:216` **yarışmada `ShotTable.useM7Table = true`, `Robot.shootOnMove = true` (`sotmTurretTolDeg = 3.5°`, `DriveControl.fireMaxScale = 0.35`, `fireTurnMaxScale = 0.18`)** ile canlı koşulduğunu kanıtlar!

---

## 2. Yarışmadan Önceki Gece Veri Toplama & Kalibrasyon Süreci (Kesin Sayılar & Süre)

### 2.1. Zaman Çizelgesi (Kanıt: `atislar.csv`, `kayit.jsonl`, `git log`, `saat.txt`)

1. **Ön Hazırlık — 18 Aralık Öğlen (Hood `0.10..0.78` Yeniden Montajı):**
   - `08:32–08:40 TRT`: `TEST 1b HoodResetTest` ile yeni hood sınırları (`0.10..0.78`) belirlendi.
   - `12:53–13:08 TRT`: `ShooterTunar` ile flywheel FF/plant yenilendi (`veri/tuner-20261218-1253`, `1308`).
   - **`13:14:15 → 13:22:42 TRT` (`8,5 dakika`):** `TEST 5 - Atis tablosu` ile **`27` atış** (`id 1..27`, `26.7"–50.3"`, `hood = 0.35, 0.50`, `RPM = 1273..1573`) alındı (`veri/test5-20261218-1323/atislar.csv`).
   - `13:34:53 TRT`: `c835c97` commit'i (`OLD_M7`) ve `13:35:30` APK yüklemesi (**toplam 21 dk**). `14:23:11`: kova 3-top burst doğrulaması sonrası `useM7Table = true` default yapıldı (`kayit.jsonl:219`).

2. **Yarışmadan Önceki Gece — 19 Aralık 01:25–02:27 TRT (`FIT_A` Nihai Kalibrasyonu):**
   - **`01:25:16 TRT`:** `Robot.shootOnMove = false` (`kayit.jsonl:239`); `01:28:06 TRT` commit `3f05559` ile `TEST 5 (ShotTableTuner)` içinde `setManualCalibration` (SOTM/HOOD_LAG kilidi kapalı) açıldı.
   - **`01:25:30 → 01:58:19 TRT` (`32,8 dakika` kesintisiz saha ölçümü!):**
     - Kayıt dosyası: `veri/2026-12-19_015921/zaganos/atislar.csv` (satır 301–427, `id 1..127`) + `20261218-162402-TEST_5_-_Atis_tablosu.csv` (31 MB tam telemetri).
     - **Toplam kayıt:** **`127` top kaydı**, **`69` tekil `(mesafe, hood, hedef RPM)` ayarı**, **`16` farklı `(mesafe, hood)` çifti**, **`10` hood konumu (`0.20..0.75`)**, yalnızca **6 ana mesafe** (`24.2"`, `33.7"`, `51.8"`, `54.3"`, `71.3"`, `77.6"` + 1'er prob `41.8"`, `47.5"`):

| Mesafe `d` | Denenen Hood(lar) | Top Sayısı (`id`) | Zaman Aralığı (TRT) | Taranan `RPM` Bandı | Amaç (Fizik Çıkarımı) |
|---:|---|---:|---|---|---|
| `24.2 in` | `0.200` | `12` (`2..13`) | `01:26:25 → 01:29:53` | `1198..1548` | Yakın/dik açı (`~74°`) alt-üst kenar parantezi |
| `33.7 in` | `0.200`, `0.300` | `21` (`14..34`) | `01:30:22 → 01:35:53` | `1223..1448` | Düşük hood `θ_0` ve `θ_slope` ayrımı |
| `51.8 in` | `0.28, 0.40, 0.50, 0.55` | `39` (`40..78`) | `01:38:21 → 01:45:19` | `1298..1573` | Orta mesafede **4 farklı hood** → `k_v(h)` ve `θ(h)` dikey çözünürlüğü |
| `54.3–54.4 in` | `0.30, 0.55, 0.75` | `11` (`36..39, 121..127`) | `01:37:12..01:38:04`, `01:57:07..01:58:19` | `1298..1473` | Yüksek hood (`0.75`) doğrulaması |
| `71.3 in` | `0.600`, `0.700` | `32` (`79..110`) | `01:47:25 → 01:53:54` | `1398..1573` | Uzun menzil sürükleme (`c_d`) + yüksek hood eğimi |
| `77.6 in` | `0.750` | `10` (`111..120`) | `01:55:11 → 01:56:47` | `1398..1573` | En uzak kalibrasyon çapası (`~57°` çıkış) |
| *(Prob: `47.5"`, `41.8"`)* | `0.350`, `0.300` | `2` (`1`, `35`) | `01:25:30`, `01:36:33` | `1548`, `1298` | Başlangıç / geçiş kontrolü |

   - **`01:59:21 TRT`:** `./robot-yerel cek` ile tam yedek çekildi (`veri/2026-12-19_015921/`).
   - **`01:59:21 → 02:27:06 TRT` (`27,7 dakika` fit + tablo üretimi + masaüstü doğrulama):**
     - `FIT_A` ve `FIT_A_NODKV` parametreleri fit edildi, `ShotTableGen` ile 32.760 hücreli `m7_shot_table.bin` (`524.656 B`) üretilip `Check 0/1/2` 3B RK4 doğrulamasından geçti, `TunaBucketTeleOp` canlı `A/B` preset geçişi eklendi ve `RobotDesk` testleri geçirilip **`7a3c1fb`** commit edildi (`02:27:06 TRT`).
   - **`02:27:29 TRT`:** Yeni APK robota yüklendi (`kayit.jsonl:240`); `02:28:56`: `Robot.shootOnMove = true`, `physAimBias = 0` kaydedildi.
   - **`03:23–03:37 TRT`:** `teleop_2026-12-19_0325` doğrulama koşusunda `23.4"–72.3"` arası **67 TeleOp atışı** yapıldı (çekirdek kalibrasyon-to-APK süresi **`62,0 dakika`**; ön kontrol + son doğrulama dahil ~2 saat).

### 2.2. Kanıt vs Çıkarım Ayrımı (Şeffaflık)
- **Doğrudan Kanıt:** `atislar.csv` satır 301–427 (`127` top, `69` tekil `(d, hood, RPM)` ayarı, `01:25:30 → 01:58:19 TRT`), `kayit.jsonl` L239–244, `git show 7a3c1fb`, `m7_shot_table.bin` binary header (`FIT_A` katsayıları), `TunaBucketTeleOp.java:87` `@Doc` metnindeki `HIVE 1.46in` / `Bucket 0.73in` değerleri.
- **Sınır / Çıkarım:** `atislar.csv`'deki `sonuc` sütunu bu oturumda `?` olarak kayıtlıdır (çarpma/üstten/alttan/girdi etiketleri sahada canlı/harici not alınarak offline fit'e girilmiştir); 19 Ara geceki fit scripti `kaynak/` reposuna commit edilmemiştir. Dolayısıyla `1.46 in` ve `0.73 in` değerlerinin kaynağı kod içi belgeleme (`TunaBucketTeleOp.java:87`) olup ham kalıntı tablosu repoda değildir.

### 2.3. Bu Süreç Bir Takıma Neden Saatler/Günler Kazandırır?
1. **6 mesafeden tüm `25"–110"` 3B sahayı üretir:** Her 5 inçte 18 farklı mesafe + hareketli hızları ölçmek yerine, 6 mesafede birkaç farklı hood ile RPM'i alt/üst kenara çarpıtarak `32.760` hücreli tam 3B `(d, v_rad, hood)` tablosu ~1 saatte biter.
2. **Hedef değişince sıfır yeniden ölçüm (`TunaBucketTeleOp` / `BucketShotSolver`):** Atölyede 59,6" yüksekliğindeki HIVE yerine yerdeki 26 cm (`10.24"`) kovaya atış stress testi yaparken tek satırda `bucketHeightIn = 10.24`, `bucketDiameterIn = 10.24` girildi; `BucketShotSolver` aynı `FIT_A` fiziğiyle `2.856` hücreli 3B RK4+SOTM tablosunu **<50 ms**'de üretti (`RobotDesk.java:1897`), sahadaki `ShotTableM7Builder` ise tüm `46×20×18` HIVE tablosunu arka plan thread'inde yeniden kurabilir (`<250 ms` laptop testi, `RobotDesk.java:1769`).
3. **Erken saha doğrulaması (`yildizli-20261216-4de4-uzak`):** Daha 16 Aralık'ta `k_v(hood)` fizik modeline geçildiği anda **47,60 in** mesafeden **1,20 saniyede ★ 4/4 uzak burst** (`hood=0.380`, çıkış `1343–1365 RPM`, taret hatası `-0.21°..-0.29°`) tutturuldu.

---

## 3. CR Servo En Uzak Köşe Limiti vs Saha İçi İsabet (Geometrik + Maç Kanıtı)

### 3.1. Donanımsal Kök Neden: CR Servo Stiction Uçurumu & Zorunlu HOLD Ölü Bandı
- **Stiction uçurumu (`Turret.java:244–249`, `qual2-match1-oncesi/zaganos/tunable.json:51–113`):**
  - `+` yön: `p = 0.052 → 0,0°/s`, `p = 0.055 → 76,1°/s`, `p = 0.057 → 139,9°/s`!
  - `-` yön: `p = 0.064 → 0,0°/s`, `p = 0.065 → 80,3°/s`, `p = 0.074 → 145,0°/s`!
  - `0,001–0,003` güç artışıyla hız sıfırdan doğrudan **`76–80°/s`**'ye sıçrar; `< 50°/s` kararlı yumuşak hız bölgesi fiziksel olarak yoktur (`Turret.java:279–280`).
- **Minimum kuantum hareketi:** `deadTimeSec = 74 ms` + `coastSec = 83 ms` ile `approachVMin = 50°/s` dahi minimum **`50 × 0.083 = 4,15°`** (breakaway `76°/s`'de **`6,3°`**) kayma mesafesi üretir.
- **Zorunlu HOLD ölü bandı:** `toleranceDeg = 2,5°`, **`holdEnter = 0,75 × 2,5° = ±1,88°`**, **`holdExit = 0,96 × 2,5° = ±2,40°`** (`tunable.json:110–122`). Bu bant daraltılırsa CR servo hedef etrafında sürekli vur-dur salınıma ("clicking") girer (4 Aralık'ta taret dişlisini iki kez kıran sebep, `03_turret_control.tex:13,20`).
- **Canlı log kanıtı (`veri/diag_1703/Match-0-TEST_6_-_Tuna_Bucket.txt:91–110`):** Taret `HOLD` modunda `e = 1,4° → 2,3°` bandında güç=0 bekler; yalnızca `e = 2,4°` (`holdExit`) eşiğini aşınca `p = 0,056` darbe vurup `e = 0,5°` civarına sıçrar ve yeniden `HOLD`'a oturur.

### 3.2. Geometrik "Çifte Darbe" Hesabı: Mesafe × Eğik Ağız İzdüşümü
HIVE ağzı **`20,0 in`** genişliğinde, **`2,8 in`** çaplı (`r = 1,4 in`) top için:
- İzdüşüm net yarı genişliği (alt dikdörtgen bölgesi `s ≤ +0.61"`): `W_eff/2 = 10,0 · cos(approach) - 1,4 in`
- Beşgen üst çatıda (`s = +2,5"`): ağız genişliği `14,0"` tepede sıfıra daraldığı için `W_eff/2 = 10,0 · ((14 - 9.5)/(14 - 7.61)) · cos(approach) - 1,4 in`
- Taret açı hatasının yanal sapması: `y_err = d · sin(|err|)`

| Saha Konumu (`FieldGeom`, duvar `1.5..142.5"`) | Mesafe `d` | Yaklaşma `|α|` | Net Yarı Genişlik `W_eff/2` | Kenar Açı Bütçesi (`asin`) | `1,0°` Sapma | `1,5°` Sapma | **`1,88°` (HOLD Giriş)** | **`2,50°` (Atış Kapısı)** | Değerlendirme |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Yakın cephe (`59.3, 22.0`) | `34.2"` | `0.0°` | **`8.60"`** | **`±14.55°`** | `0.60"` | `0.90"` | `1.12"` (%13) | `1.49"` (%17) | Devasa marj |
| Tipik TeleOp (`40.0, 18.0`) | `42.8"` | `26.7°` | **`7.53"`** | **`±10.13°`** | `0.75"` | `1.12"` | `1.40"` (%19) | `1.87"` (%25) | Çok rahat girer |
| Oto-6 / ShotSpot (`32.0, 14.0`) | `50.3"` | `32.8°` | **`7.00"`** | **`±8.01°`** | `0.88"` | `1.32"` | `1.65"` (%24) | `2.19"` (%31) | Çok rahat girer |
| Kendi taraf köşe (`10.5, 10.5`) | `66.8"` | `46.8°` | `5.44"` | `±4.67°` | `1.17"` | `1.75"` | `2.19"` (%40) | `2.92"` (%54) | Hâlâ güvenli |
| **En uzak karşı köşe (`133.5, 10.5`)** | **`87.2"`** | **`58.4°`** | **`3.84"`** *(çatı `2.29"`)* | **`±2.53°`** *(çatı `±1.47°`)* | `1.52"` | `2.28"` | **`2.86"` (%75!)** | **`3.80"` (%99!)** | **HOLD bandı + 1" poz sapması = KENARDAN KAÇIŞ!** |
| Karşı duvar orta-alt (`133.5, 25.0`) | `80.6"` | `67.2°` | **`2.48"`** | **`±1.76°`** | `1.41"` | `2.11"` | **`2.64"` (%106!)** | **`3.51"` (%142!)** | **HOLD bandı ağızdan GENİŞ!** |

### 3.3. Gerçek Yarışma Maçları (`Q2 / Q8 / Q14 / Q20 / Q25`) & En Uzak Köşe Testi Verileri

**A) 5 Eleme Maçı (Quals) Tam Atış Dağılımı (`n = 126` atış, `veri/matches.json` run CSV'lerinden `just_shot == 1`):**

| Maç & Faz | Atış (`n`) | Mesafe Aralığı (Medyan) | `|turret_err|` Medyan / Ort / P90 / Max | Yanal Sapma `d·sin(|e|)` Medyan / Max | `|approach|` Medyan / Max | Hood Aralığı |
|---|---:|---|---|---|---|---|
| **Q2 (Maç 1, WIN)** Oto | `4` | `49.9"` (`49.9"`) | `1.88° / 1.86° / 1.88° / 1.91°` | `1.63" / 1.66"` | `28.8° / 28.8°` | `0.58` |
| **Q2** TeleOp | `18` | `34.3–47.8"` (`39.5"`) | `1.39° / 2.00° / 2.34° / 14.08°*` | `0.87" / 10.70"*` | `24.2° / 47.6°` | `0.29–0.54` |
| **Q8 (Maç 2, WIN)** Oto | `10` | `27.2–49.8"` (`27.3"`) | `0.69° / 1.00° / 1.93° / 2.29°` | `0.55" / 1.09"` | `24.2° / 24.3°` | `0.15–0.58` |
| **Q8** TeleOp | `25` | `37.1–54.6"` (`47.1"`) | `1.13° / 1.15° / 1.69° / 3.79°` | `0.74" / 3.61"` | `23.8° / 40.1°` | `0.35–0.61` |
| **Q14 (Maç 3)** Oto *(TeleOp 0: nektar sıkıştı)* | `11` | `27.2–49.8"` (`27.3"`) | `1.14° / 1.25° / 1.97° / 2.25°` | `0.81" / 1.07"` | `24.1° / 24.4°` | `0.15–0.58` |
| **Q20 (Maç 4)** Oto | `10` | `27.2–49.8"` (`27.2"`) | `1.32° / 1.26° / 1.99° / 2.04°` | `0.96" / 1.26"` | `23.9° / 24.6°` | `0.15–0.58` |
| **Q20** TeleOp | `21` | `33.5–57.9"` (`43.0"`) | `0.91° / 0.99° / 1.70° / 2.57°` | `0.61" / 1.65"` | `30.1° / 48.9°` | `0.26–0.70` |
| **Q25 (Maç 5)** Oto | `10` | `27.2–49.8"` (`27.4"`) | `0.93° / 0.97° / 1.76° / 1.97°` | `0.56" / 0.94"` | `24.4° / 24.6°` | `0.15–0.58` |
| **Q25** TeleOp | `17` | `28.0–56.2"` (`35.8"`) | `1.22° / 1.34° / 2.04° / 4.88°` | `0.72" / 3.41"` | `28.0° / 47.8°` | `0.17–0.69` |

**B) Mesafe Bantlarına Göre Özet (Quals + 19 Ara Saha En Uzak Köşe Testi):**

| Mesafe Bandı | Kaynak | Atış (`n`) | `|turret_err|` Medyan / P90 / Max | Yanal Sapma Medyan / Max | Net Yarı Genişlik Karşılaştırması |
|---|---|---:|---|---|---|
| `< 35 in` | Quals (`Q2–Q25`) | `41` | `1.31° / 1.97° / 2.29°` | **`0.72" / 1.09"`** | `~7.7"` marjın sadece **%9'u** |
| `35–50 in` | Quals (`Q2–Q25`) | `73` | `1.03° / 1.91° / 14.08°` | **`0.78" / 10.70"`** | `~7.5"` marjın sadece **%10'u** |
| `50–65 in` | Quals (`Q2–Q25`) | `12` | `0.77° / 1.78° / 3.79°` | **`0.74" / 3.61"`** | `~6.5"` marjın sadece **%11'i** |
| `65–85 in` (`66.3–67.9"`) | 19 Ara saha (`shots-20261219.csv`) | `7` | `0.81° / — / 1.24°` | `0.94" / 1.47"` | `~5.4"` marjın ~%17–27'si |
| **`85+ in` (`88.1–89.4"`, en uzak köşe `(9.4..10.9, 9.7) → BLUE A`)** | **19 Ara `12:10 TRT` (`shots-20261219.csv`)** | **`6`** | **`1.14° / — / 1.30°`** | **`1.76" / 2.03"`** | **`3.84"` marjın %46–53'ünü tek başına yer** (`hood=0.780`, `1544–1549 RPM`) |

---

## 4. Kullanılabilecek Hazır Grafik, Kod & CSV Envanteri

### 4.1. Hazır Vektör PDF Grafikler (`kaynak/docs/tech_doc/figures/`)
- `fig_shot_engine_geometry.pdf`
- `fig_ballistics_dec16.pdf`
- `fig_m7_rk4_and_4de4.pdf`
- `fig_sotm_galilean_2d.pdf`
- `fig_shot_table_detector.pdf`
- `fig_turret_ff_model.pdf`
- `fig_turret_step_waveform.pdf` & `fig_turret_live_steps.pdf`
- Üretim betiği: `kaynak/docs/tech_doc/scripts/gen_plots.py`

### 4.2. Ham & İşlenmiş Veri / CSV / Binary Dosyaları
- `kaynak/TeamCode/src/main/resources/m7_shot_table.bin` (`FIT_A`, 32.760 hücre, 513 KB)
- `veri/2026-12-19_015921/zaganos/atislar.csv` (satır 301–427, 127 top / 69 ayar)
- `veri/2026-12-19_015921/zaganos/runs/20261218-162402-TEST_5_-_Atis_tablosu.csv` (31 MB)
- `veri/teleop_2026-12-19_0325/zaganos/runs/20261218-182306-KIRMIZI_TeleOp.csv` (67 atış doğrulama)
- `veri/test5-20261218-1323/atislar.csv` (18 Ara öğlen 27 atış / 8,5 dk)
- `analiz/2026-12-16/tum_atislar_20261216.csv` (127 tekil atış)
- `veri/yildizli-20261216-4de4-uzak/burst_4de4_slice.csv` (★ 4/4 uzak burst, 1.20 s)
- `veri/matches.json` (Q2, Q8, Q14, Q20, Q25)
- `veri/diag_1715/shots-20261219.csv` (383 atış — `12:10 TRT` `88.1–89.4"` en uzak köşe dahil)
- `veri/diag_1703/Match-0-TEST_6_-_Tuna_Bucket.txt` (CR servo HOLD ölü bandı canlı logu)
