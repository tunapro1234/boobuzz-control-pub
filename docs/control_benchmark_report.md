# FTC 25577 Zağanos · Kontrol Mühendisliği Karşılaştırma Raporu ve Ham Veri Envanteri

**Hazırlanma Amacı:** Chief Delphi teknik paylaşımı ve `boobuzz.tunapro.xyz/docs/` mühendislik dokümantasyonu için **Shooter** ve **Turret** kontrol sistemlerinin standart FTC yaklaşımlarıyla kanıta dayalı, sayısal karşılaştırması.  
**Veri Kapsamı:** 9–19 Aralık 2026 arası gerçek robot sistem tanılama (tuner) koşuları, 60+ toplu seri atış tezgâh testleri, masaüstü `MatchDesk`/`SimBasit` simülasyonları ve 19 Aralık 2026 turnuva maç logları (Practice 1–2, Qual 2, 8, 14, 20, 25 ve Playoff M4–M6).  
**Kod Referansı:** Bu depodaki `shooter/java/`, `turret/java/` ve `shot-engine/java/` referans kaynakları (`Shooter.java`, `ShooterTunarCore.java`, `Turret.java`, `TurretTunarCore.java`, `ShotTableM7.java`, `ShotPhysics.java`, `FieldGeom.java`). *(Not: Robot dosya saatleri UTC-6'dır; İstanbul saatinden 9 saat geridedir.)*

---

## Yönetici Özeti (Tek Bakışta Sayılar)

| Sistem & Metrik | Standart FTC Yaklaşımı | Zağanos Son Sistem (Aralık 2026) | Kanıt Kaynağı |
|---|---|---|---|
| **Shooter · Sentetik Top Toparlanma (`recMs`)** | `479–803 ms` (Lambda PI) / `235–316 ms` (Tyreus-Luyben) | **`167 ms`** (`FSA_QUAD25`, 18 Ara) / `140–221 ms` (15 Ara) | `tuner-20261218-1308`, `tunar3`, `tunar4` |
| **Shooter · Canlı 4-Top Seri Yayılım (Spread)** | `49.3 RPM` (Eski PI @ 10.65 V) | **`23.3 RPM`** (10.9 V) / **`6.2 RPM`** (9.19 V düşük akü!) | `fresh_merged.csv`, `2026-12-15_015848` |
| **Shooter · Atış Sonrası Aşım (Overshoot)** | `+39.8 RPM` ham (`+19.5` 80 ms ort.) | **`+6.7..+7.7 RPM`** ham (**`+4.3..+4.9`** 80 ms ort.) | `fresh_merged.csv` |
| **Shooter · Turnuva Maç İçi Ortalama `ΔRPM`** | Voltaj komp. olmadan `12.5→10.0 V`'ta **`-402..-442 RPM`** | **`-0.5` ile `-10.7 RPM`** (`min_bat_raw = 8.56–9.04 V` iken!) | Q2, Q8, Q14 Oto, Q20, Q25 maç CSV'leri |
| **Shooter · Skor Kabul Penceresi (`30"–70"`)** | — (Fiziksel sınır) | Güvenli: **`±58.9..±68.6 RPM`** · Dudak sınırı: **`±66.0..±76.8 RPM`** | `m7_shot_table.bin` + RK4 |
| **Turret · 170°–217° Büyük Adım Yerleşme / Aşım** | Klasik PID: 74–78 ms ölü zamanda limit cycle (`±2–5°` salınım) | **`0.95–1.23 s`**, **`0.00°–0.05°` aşım** | `20261213-110653-live.csv`, `20261218-145401-pos.txt` |
| **Turret · Turnuva Maç İçi Atış Anı `\|turret_err\|`** | Şasi dönüşünde FF'siz gecikme / `±3–10°` | **`0.97°–1.34°`** (Q8, Q20, Q25) · SOTM sürüşte **`0.45°`** ort. | Q8, Q20, Q25, `lead-20261217` |
| **Turret · Seyir Hızı & HIVE Açı Toleransı** | — | **`155–189 °/s`** (tepe `207 °/s`) · Pencere **`±7.0°..±16.0°`** (`70"–30"`) | `FieldGeom.java` + Q2/Q8/Q20/Q25 |
| **Dürüst Mühendislik Uyarıları (Sahadan)** | — | 1) Playoff kayış atınca tek motorda FSA `1.00↔0.00` (5.5 Hz) halüsinasyonu<br>2) `hood=0.10` iken `+11.5°..+22.8°` kablo takılması (11/11 stall yalnız `+` yönde) + `MainTeleOp` `clearLatch()` eksikliği | `diag_1703/080237`, `diag_1715/081240`, Q8/Q20/Q25/P1/P2 CSV |

---

# BÖLÜM A · SHOOTER KONTROL SİSTEMİ KARŞILAŞTIRMASI

## A.1 Donanım Gerçeği ve Bizim Son Algoritmamız (`Shooter.java`)

### Fiziksel Donanım ve Ölçülen Tesis Parametreleri
- **Tahrik:** 2× goBILDA 6000 RPM Yellow Jacket motor (`shooter1`, `shooter2`), GT2 kayışla mekanik bağlı, tek Rhino atış tekeri.
- **Sensör:** Studica Cypher MAX (`2048 tick/tur`), teker 27T → enkoder 35T (`wheelPerMotor = 35/27 = 1.2963`), REV Control Hub donanım kuadratür girişi + 16-bit hız taşma düzeltmesi (`EncoderVelocity`).
- **Tesis Kimliği (18 Aralık Turnuva Öncesi Final Kalibrasyon — `veri/tuner-20261218-1308/20261218-040447-summary.txt`):**
  - Motor sağlık oranı: `shooter1 = 653.2 RPM`, `shooter2 = 655.5 RPM` → **`m2/m1 = 1.00`** (`PASS`).
  - İleri besleme (750–1550 RPM çalışma bandı): `kS = 0.2406`, `kV = 0.0002971 u/RPM`, **`R² = 0.99147`** (15 Ara `tunar3`'te `R² = 0.99543`, 18 Ara akşam `170055`'te `R² = 0.99665`).
  - Dinamik tesis: ölü zaman **`L = 0.053 s`**, ivme kazancı **`b0 = 4463 RPM/(u·s)`**, zaman sabiti **`τ = 0.636 s`**, statik kazanç `K = 3408 RPM/u`, serbest sürtünme sönüm sabiti `τ_coast = 0.79 s`.
  - Sensör gürültüsü: 1000–1250 RPM'de enkoder 1× tur frekansında (`13.85–17.19 Hz`) `4.8–10.2 RPM` genlikli sinüs salınımı (DFT zirvesi `14.20–17.60 Hz`, oran `1.024–1.026`).
  - Tek yönlü tahrik: `allowNegativePower = false` (kayış ömrü için ters fren yasak — aşım yalnız `τ_coast = 0.79 s` sürtünmeyle iner).

### Bizim Son Kontrol Yasamız: `FSA_QUAD25` + 50 ms Ham FF-Only Voltaj Kompanzasyonu + Offset-Free `distU`
`Shooter.java` dört katmanı tek bir deterministik, döngü içi **sıfır bellek tahsisli (zero-GC)** boru hattında birleştirir:

1. **Zaman-Bazlı Alçak Geçiren Filtre (`τ_f = 0.028 s`):** 14–17 Hz 1× enkoder gürültüsünü ~2.5× bastırır (`std raw 9.1 → filt 7.1 RPM`, 1250 RPM'de `5.5 → 3.9 RPM`), ancak `28 ms` ek faz gecikmesi getirir — bu gecikme doğrudan öngörücü ufkuna eklenir: **`L_eff = L + τ_f = 53 + 28 = 81 ms`**.
2. **Manitius–Olbrot Sonlu Spektrum Atama (FSA) Durum Öngörücüsü (`predictRpm`):**
   - Klasik Smith Predictor'ın aksine paralel açık-döngü model koşturmaz (top darbesinde drift yapmaz).
   - 64 elemanlı sabit halka tamponda (`histU`, `histP`, `histDt`) son `L_eff = 81 ms` boyunca **zaten uygulanmış** 12 V-eşdeğer güçleri (`u_eff = p · V_clamp / 12`) saklar.
   - Her döngüde **gerçek filtrelenmiş ölçümden (`y_f`) yeniden başlayarak** uçuş hâlindeki komutları ileri integre eder:
   $$\frac{d\hat{\omega}}{dt} = \begin{cases} -\dfrac{\hat{\omega}}{\tau_{\text{coast}}}, & p_k \le 10^{-4} \\[6pt] b_0 \cdot \Bigl(u_{\text{eff},k} - (k_S + k_V \hat{\omega} + d_u)\Bigr), & p_k > 10^{-4} \end{cases}$$
   - Burada `d_u = (k_I · integ) · V_clamp / 12` **offset-free bozucu kestirimi (`distU`)** olup, 16 Aralık'ta keşfedilen kayış/sürtünme kaymasının (`-30 RPM` kalıcı ofset) öngörücü tarafından maskelenmesini engeller (`integ` gerçek ölçülen hata `measErr = target - rpm` üzerinden birikir).
3. **$C^1$-Pürüzsüz Kuadratik-P (`FSA_QUAD25`) + Sınırlı İntegral:**
   $$e = \omega_{\text{tgt}} - \hat{\omega}(t + L_{\text{eff}})$$
   $$u_{\text{base}} = \underbrace{(k_S + k_V \omega_{\text{tgt}})\cdot \frac{12}{\operatorname{clip}(V_{\text{raw}},\,9,\,14)}}_{\text{50 ms Ham FF-Only Voltaj Komp.}} + k_P e + k_Q e|e| + k_I \int_{|e_{\text{meas}}|<30} e_{\text{meas}}\,dt$$
   - Küçük hatada (`|e| < 10 RPM`): $k_Q e|e| < 0.046$ → neredeyse saf yumuşak PI (sıfır titreşim, minimum aşım).
   - Büyük top düşüşünde (`e ≈ 80–150 RPM`): $k_Q e|e|$ motoru pürüzsüzce `p = 1.00` tam güce çıkarır (`bang-bang` gibi `p = 0` kesme/chatter yapmaz).
   - **Manitius–Olbrot Kararlılık Üst Sınırı (`ShooterTunarCore.java`):** 13.5 V taze pilde kararsızlığı önlemek için:
     $$k_Q = \min\!\left(\frac{\text{headroom}}{25^2},\; \frac{0.11}{b_0 \cdot L}\right)$$
   - Final 18 Aralık canlı kazançları: `kS = 0.2406` (son FF güncellemesi `0.2628`), `kV = 0.0002971` (`0.0002812`), `kP = 0.002359`, `kQ = 0.000465`, `kI = 0.0005`, `iZone = 30 RPM`, `L = 0.053 s`, `b0 = 4462.5`, `τ_f = 0.028 s`.
4. **Otomatik 6-Aşamalı `TEST 3 - Shooter tunar` (`ShooterTunarCore.java`, saf Java):**
   - **Stage 0 (`MOTOR`):** `shooter1` ve `shooter2`'yi ayrı ayrı sürer (`m2/m1` oranı & yön doğrulaması).
   - **Stage 1 (`FF`):** `u = 0.35 → 1.00` açık çevrim basamaklarıyla 12 V-eşdeğer `(kS, kV)` + histerezis ölçümü.
   - **Stage 2 (`PLANT`):** Yüksek SNR'lı darbe (`u = 0.90`, `650 → ~1150 RPM`) ile doğrudan `(L, b0)` + büyük aşağı basamakla `(K, τ)`.
   - **Stage 3 (`NOISE`):** `1000 / 1250 RPM` FF-only gürültü, DFT 1× enkoder spektrumu ve güç titreşimi sınırı.
   - **Stage 4 (`RELAY`):** `1100 RPM` etrafında röle salınım testi (`Ku`, `Pu`).
   - **Stage 5 (`VALIDATE`):** **11–13 kontrolcü adayını** doğrudan robot üzerinde `600 → 1250 RPM` adım + `100–140 ms` sentetik `FLOAT` top düşüşü üzerinde kafa kafaya yarıştırır, prensipli maliyet skoruyla kazananı otomatik kaydeder.

---

## A.2 Sayısal Karşılaştırma: Bizim Algoritma vs Standart FTC Yöntemleri

### 1) Neden Standart Yöntemler Ölü Zamanlı (`L = 53 ms`) Flywheel'de Zorlanır?

| Kontrol Mimarisi | FTC Takımlarında Kullanımı | `L = 53 ms` + `τ_f = 28 ms` (`L_eff = 81 ms`) Altında Fiziksel Davranış |
|---|---|---|
| **Yalnız FF (Açık Çevrim)** | Basit takımlar (`setPower(ff)`) | Sıfır geri besleme. Top darbesinde (`-100..-200 RPM`) toparlanma yalnız doğal zaman sabitiyle (`τ = 0.64–0.73 s`, 3τ ≈ `1.9–2.2 s`) gerçekleşir. Pil `12.5→10.0 V` düştüğünde **`-402..-442 RPM`** sapar (skor penceresinin **6.5–7× dışı**). |
| **FTC `RUN_USING_ENCODER` / Standart PID (`deadTime = 0`)** | Çoğu FTC takımı (REV Hub dahili PIDF veya düz yazılım PID) | REV Hub dahili velocity PID'i `16-bit` hız sınırlıdır, tek-yönlü `allowNegativePower=false` desteklemez ve `53 ms` ölü zamanı modellemez. Yüksek `kP`'de `1/(4L)` faz sınırı aşılır ve `14–17 Hz` 1× enkoder gürültüsünü doğrudan güç titreşimine çevirir (`stdPow` patlar, aşım `+30..+60 RPM`). Güvenli düşük `kP`'de (`STABLE`/`FAST`) ise 4-top seri atışta toparlanamaz (`recMs = 479–803 ms`). |
| **Klasik `FF + PI` (`STABLE`, `FAST`, `TUNED_IMC`, `Tyreus-Luyben`, `SIMC_PID`)** | İleri seviye FTC takımları (sistem tanılama + klasik kurallar) | Ölü zaman telafisiz en iyi çizgisel uzlaşma. `Tyreus-Luyben` ve `SIMC_PID`, `STABLE/FAST`'a göre toparlanmayı `~2.3×` hızlandırır (`549 → 235 ms`), ancak `L = 53 ms` yüzünden hâlâ **`15.5–19.4 RPM`** adım aşımı, **`13.3–16.3 RPM`** drop aşımı ve `0.87–0.94` güç tavanında kalarak yavaş seri toparlanma (`235–316 ms`) üretir. |
| **Lineer FSA (`FSA_BAL`, `FSA_CRISP`, `FSA_FAST`)** | Akademik ölü-zaman kontrolü (Manitius–Olbrot) | Ölü zaman faz gecikmesini iptal ettiği için aşımı **`3.0–5.7 RPM`** düzeyine (3–4× düşüş) ve `stdRpm`'i **`2.9–4.5 RPM`**'e indirir. Ancak sentetik tek-düşüşte parlamasına karşın, gerçek 4-toplu seri atışta doğrusal `kP` motoru `1.00` tam güce çıkaramadığı için (`pMax = 0.79–0.88`, `0 ms @ 1.0`) 2. topta `-42.6 RPM` çökme bırakır. |
| **Predictive Bang-Bang (`FSA_BANG20`)** | Hızlı toparlanma hibriti | `|e| > 20 RPM` eşiğinde anında `1.00` veya `0.00` basar (`recMs = 179 ms`). Ancak eşik geçişlerinde kesintili `p = 0.00` kesmeleri (chatter) üretir; sıkı 4-top seride yayılım `60.7 RPM`'e çıkabilir. |
| **`FSA_QUAD25` (Bizim Final Sistem)** | FSA + $C^1$-Pürüzsüz Quad-P + Kararlılık Sınırı + 50 ms FF-Only + `distU` | **Hem en hızlı toparlanma (`167 ms`), hem en düşük steady gürültü (`2.7 RPM`), hem en düşük canlı aşım (`+4.3..+4.9 RPM`), hem de `9.19 V` düşük aküde `6.2 RPM` 4-top yayılımı.** |

---

### 2) On-Robot Doğrulama Tablosu A — 18 Aralık Turnuva Öncesi Final Koşu (`tuner-20261218-1308`)
Kaynak: `veri/tuner-20261218-1308/20261218-040447-summary.txt` (Sağlıklı 2 motor `m2/m1 = 1.00`, `11.8–12.6 V`, `600 → 1250 RPM` basamak + `140 ms` sentetik top düşüşü; **skor düşük = daha iyi**).

| Sıra | Aday Kontrolcü | Kategori | Skor ↓ | Rise (s) | Step Ov (RPM) | Settle `±20` (s) | Sentetik Drop (RPM) | **Toparlanma `recMs`** | **Drop Ov (RPM)** | `pMax` | `stdRpm` (RPM) | `stdPow` (u) | Kalıcı Hata (low / top) |
|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **1** | **`FSA_QUAD25`** | **FSA + Quad-P (Bizim Final)** | **`4.79`** | **`0.32`** | **`5.4`** | **`0.51`** | `199` | **`167 ms`** | **`5.5`** | **`1.00`** | **`2.7`** | `0.0144` | `+5.1 / +9.9` |
| 2 | `FSA_BANG20` | FSA + Bang-Bang (`±20`) | `5.08` | `0.32` | `7.3` | `1.14` | `198` | `179 ms` | `6.0` | `1.00` | `2.8` | `0.0051` | `+11.1 / +12.4` |
| 3 | `FSA_PID` | Lineer FSA + D-on-meas | `5.47` | `0.34` | `5.4` | `0.54` | `207` | `238 ms` | `5.0` | `1.00` | `3.1` | `0.0098` | `+6.5 / +12.8` |
| 4 | `FSA_FAST` | Lineer FSA (Agresif) | `5.49` | `0.32` | `6.8` | `0.50` | `203` | `225 ms` | `5.8` | `1.00` | `2.9` | `0.0107` | `+7.4 / +11.1` |
| 5 | `FSA_CRISP` | Lineer FSA (Orta-Hızlı) | `5.64` | `0.33` | `8.0` | `0.93` | `186` | `226 ms` | `5.0` | `1.00` | `2.9` | `0.0075` | `+7.4 / +12.4` |
| 6 | `FSA_BAL` | Lineer FSA (Dengeli) | `6.81` | `0.34` | `8.8` | `1.29` | `188` | `252 ms` | `8.0` | `0.97` | `3.6` | `0.0058` | `+9.2 / +16.4` |
| 7 | **`SIMC_PID`** | **Klasik FF+PID (D-on-meas)** | `7.80` | `0.35` | `15.5` | `1.14` | `226` | `244 ms` | `13.3` | `0.94` | `5.9` | `0.0088` | `+4.3 / +10.1` |
| 8 | **`TYREUS-LUYBEN`** | **Klasik FF+PI (Röle)** | `9.02` | `0.32` | `19.4` | `1.13` | `218` | `235 ms` | `16.3` | `0.87` | `5.3` | `0.0061` | `+5.1 / +9.2` |
| 9 | **`FAST`** | **Klasik Lambda FF+PI** | `11.85` | `0.69` | `6.1` | `never` | `193` | `479 ms` | `9.3` | `0.66` | `6.2` | `0.0052` | `+41.1 / +41.7` |
| 10 | **`STABLE`** | **Klasik Muhafazakâr FF+PI** | `14.20` | `0.83` | `15.1` | `never` | `187` | `549 ms` | `10.1` | `0.63` | `11.2` | `0.0046` | `+87.3 / +50.2` |
| 11 | `CURRENT` *(eski bozuk FF)* | Eski ayar (`kS=0.418, bang=20`) | `19.25` | `0.29` | `16.1` | `never` | `173` | `172 ms` | `13.9` | `1.00` | `9.4` | `0.2175` | `+31.5 / +26.3` |

> **Temel Çıkarım (`tuner-20261218-1308`):** `FSA_QUAD25`, klasik `TYREUS-LUYBEN` PI'a kıyasla **adım aşımını %72** (`19.4 → 5.4 RPM`), **top düşüşü sonrası aşımı %66** (`16.3 → 5.5 RPM`), **yerleşme süresini %55** (`1.13 → 0.51 s`), **toparlanmayı %29** (`235 → 167 ms`) ve **steady RPM gürültüsünü %49** (`5.3 → 2.7 RPM`) düşürmüştür. Muhafazakâr `STABLE` PI'a göre toparlanma **3.3× daha hızlıdır** (`549 → 167 ms`).

---

### 3) İki Farklı Akü Seviyesinde (`11.5 V` vs `13.5 V`) + Erken `TUNED_IMC` Kıyaslaması
Kaynaklar: `veri/live-20261215-tunar3/20261214-164533-summary.txt` (11.5 V), `veri/live-20261215-tunar4/20261214-170820-summary.txt` (13.5 V), `veri/live-20261214-shooter/20261214-050808-summary.txt` (14 Ara PI-only), `veri/2026-12-15_190134/zaganos/shooter/ctl-20261209-122219/summary.txt` (`TUNED_IMC`, 9 Ara).

| Aday Kontrolcü | `tunar3` (11.5 V) Skor | `tunar3` Rise / StOv | `tunar3` Rec / DropOv | `tunar3` `stdRpm` / `stdPow` | `tunar4` (13.5 V) Skor | `tunar4` Rec / DropOv | `tunar4` `stdPow` |
|---|---:|---|---|---|---:|---|---:|
| `TUNED_IMC` *(9 Ara S6, `kP=0.00170, kI=0.00204`)* | — | `0.65 s` / `43.0 RPM` *(medyan)* | settle `0.53 s` *(±35 tol)* | `13.0 RPM` / `0.014` | — | — | — |
| `STABLE` (Klasik Lambda PI) | `12.03` | `1.23 s` / `16.6` | `751 ms` / `23.2` | `28.3` / `0.0049` | `67.56` | `267 ms` / `82.5` | `0.0040` |
| `FAST` (Klasik Lambda PI) | `11.17` | `1.07 s` / `19.4` | `803 ms` / `21.6` | `23.0` / `0.0068` | `35.00` | `274 ms` / `55.4` | `0.0060` |
| `TYREUS-LUYBEN` (PI) | `4.87` | `0.52 s` / `11.5` | `316 ms` / `12.3` | `6.6` / `0.0093` | — *(overspeed skip)* | — | — |
| `SIMC_PID` (D-on-meas) | `4.93` | `0.56 s` / `12.7` | `283 ms` / `11.2` | `6.5` / `0.0128` | `13.70` | `275 ms` / `29.5` | `0.0080` |
| `FSA_BAL` | `2.83` | `0.53 s` / `5.7` | `261 ms` / `4.0` | `4.5` / `0.0141` | `13.93` | `177 ms` / `28.9` | `0.0123` |
| `FSA_CRISP` | **`2.78`** | `0.51 s` / `3.7` | **`211 ms`** / `4.8` | `4.5` / `0.0201` | `14.27` | `156 ms` / `28.3` | `0.0178` |
| `FSA_FAST` | `2.86` | `0.53 s` / `3.0` | `223 ms` / `3.7` | `4.2` / `0.0277` | **`12.03`** | `151 ms` / **`24.6`** | `0.0284` |
| **`FSA_QUAD25`** *(sınır öncesi `kQ=0.000705`)* | `3.34` | `0.52 s` / **`3.7`** | `221 ms` / `4.4` | `4.3` / `0.0375` | `18.25` | **`140 ms`** / `30.7` | `0.1467` *(sınır sonrası 18 Ara: `0.0144`!)* |
| `FSA_QUAD18` *(sınırsız `kQ=0.001359` — elendi)* | `11.06` | `0.54 s` / `12.1` | `262 ms` / `17.7` | `8.0` / `0.1515` | `24.28` | `163 ms` / `31.2` | **`0.3763`** *(chatter!)* |
| `FSA_BANG20` | `3.51` | `0.54 s` / `7.3` | `224 ms` / `8.2` | `4.9` / `0.0154` | `15.69` | **`139 ms`** / `32.2` | `0.0113` |

*(Not: `tunar4` 13.5 V koşusunda sınırsız `FSA_QUAD18`'in `stdPow = 0.3763` ve `FSA_QUAD25`'in `stdPow = 0.1467` chatter ürettiği keşfedildi; ardından `kQ ≤ 0.11 / (b0·L)` Manitius–Olbrot kararlılık sınırı eklendi ve 18 Aralık koşusunda `FSA_QUAD25` `stdPow = 0.0144` ile 11 aday arasında 1. oldu!)*

---

### 4) Gerçek 4-Top Seri Atış ve Düşük Akü (`8.13–9.31 V`) Kafa Kafaya Karşılaştırması
Kaynaklar: `veri/2026-12-15_022245/fresh_merged.csv` (60 top, 1200 RPM hedef), `veri/2026-12-14_235311/atislar_api.csv` (Eski PI), `veri/2026-12-15_015848/atislar_api.csv` (`FSA_QUAD25` düşük pil), `veri/2026-12-15_020125/atislar_api.csv` (`FSA_BANG20` düşük pil).

| Kontrolcü & Canlı Test Sekansı | Min Akü (V) | İlk Spin-up (s) | Aşım (80 ms ort / ham) | Top Öncesi Hatalar / RPM (1200 hedef) | **4-Top Yayılım (`spread`)** | Maks Güç (`1.0` süresi) | Toparlanma (`recMs`) |
|---|---:|---:|---|---|---:|---|---|
| **Eski PI + Tam 12/V Komp.** (14 Ara, 4 top) | `10.65 V` | `0.851 s` | `+19.5` / `+39.8 RPM` | `+1.5, -47.8, -23.2, -36.9` | `49.3 RPM` | `0.78–0.82` (`0 ms`) | 1–3. topta dönemedi; B4: `311 ms` |
| **Lineer `FSA_FAST`** (`t=509s`, 4 top) | `11.04 V` | `0.736 s` | `+14.3` / `+26.2 RPM` | `+3.4, -42.6, -22.1, -13.0` | `46.0 RPM` | `0.79–0.84` (`0 ms`) | `187–491 ms` |
| **Lineer `FSA_FAST`** (`t=525s`, 3 top) | `10.99 V` | `0.717 s` | `+8.2` / `+10.7 RPM` | `+4.6, -15.5, -17.1` | `21.7 RPM` | `0.80–0.88` (`0 ms`) | `201–417 ms` |
| **`FSA_BANG20`** (`t=406s`, 3 top) | `10.53 V` | `0.707 s` | `+8.4` / `+10.6 RPM` | `+8.2, -16.0, +8.2` | `24.2 RPM` | `1.00` (`14–95 ms`) | `177–233 ms` |
| **`FSA_BANG20`** (`t=415s`, 4 top) | `10.96 V` | `0.750 s` | `+10.4` / `+12.8 RPM` | `-11.6, -57.6, -42.9, +3.1` | `60.7 RPM` | `1.00` (`54–111 ms`, `p=0` kesmeleri!) | `226–447 ms` |
| **`FSA_QUAD25`** (`t=480s`, 4 top) | `10.96 V` | `0.745 s` | **`+4.9` / `+6.7 RPM`** | `-1.8, -31.3, -22.6, -5.2` | `29.5 RPM` | `0.91–1.00` (`11–52 ms`) | `182–455 ms` |
| **`FSA_QUAD25`** (`t=492s`, 4 top) | `10.88 V` | `0.728 s` | **`+4.3` / `+7.7 RPM`** | **`+0.3, -16.5, -13.8, +6.8`** | **`23.3 RPM`** | `0.84–1.00` (`0–16 ms`, **sıfır `p=0` chatter**) | **`146–192 ms`** |
| **`FSA_QUAD25` (Düşük Pil B1)** (`015848`, 4 top) | **`9.19 V`** | — | — | `1222.0, 1220.4, 1215.8, 1216.3` | **`6.2 RPM`** | `1.00` (`57–106 ms`, sıfır chatter) | **`123–140 ms`** |
| **`FSA_QUAD25` (Düşük Pil B2)** (`015848`, 4 top) | **`9.31 V`** | — | — | `1212.9, 1205.2, 1219.9, 1216.6` | **`14.7 RPM`** | `1.00` (`51–116 ms`) | **`108–166 ms`** |
| `FSA_BANG20` (Düşük Pil B1) (`020125`, 4 top) | `9.04 V` | — | — | `1217.2, 1190.0, 1219.1, 1218.0` | `29.1 RPM` | `1.00` | `151–173 ms` |
| `FSA_BANG20` (Aşırı Düşük B2) (`020125`, 5 top) | `8.13 V` | — | `+22.0` / `+28.1` | `1216.1, 1202.9, 1211.1, 1207.8, 1213.3` | `13.2 RPM` | `1.00` (`151–179 ms`, 9 V altı clamp) | `228–253 ms` |

---

## A.3 Yarışma Gerçeği: Kaç RPM Hatası Top Kaçırtır?

### 1) Mesafeye Göre HIVE Kabul Penceresi (`m7_shot_table.bin` + RK4 Fizik Modeli)
BIOBUZZ HIVE hücresinin yukarı bakan beşgen ağzı `20.0 in` genişliğinde, `14.0 in` yüksekliğinde (`mouthApexIn = 14.0 in`), yataydan `60°` (`hiveTiltDeg = 30°`) eğimli ve alt kenarı `z = 53.5 in`'dedir (`FieldGeom.java`). Top çapı `2.8 in` (yarıçap `r = 1.4 in`), aerodynamic sürükleme `c_d = 0.020 m⁻¹`.
- **Güvenli Kabul Penceresi (`margin = 2.0 in`):** Top yarıçapı (`1.4 in`) + `0.6 in` güvenlik payı (`±5.0 in` ağız içi hedef aralığı) — `m7_shot_table.bin`'den doğrudan okunan gerçek değerler.
- **Fiziksel Dudak Sınırı (`margin = 1.4 in`):** Yalnızca top yarıçapı (`±5.6 in`) — bunun dışındaki her RPM sapması **kesin olarak HIVE alt dudağına çarpar (kısa düşer) veya üst kenardan aşar!**

| Mesafe `d` (in) | `hoodOpt` | Çıkış Açısı (`°`) | Hedef `rpmMid` | **Güvenli Pencere (`m=2.0"`)** `rpmMin..rpmMax` | **Güvenli `±RPM` (`%`)** | **Fiziksel Dudak Sınırı (`m=1.4"`) `±RPM`** | Uçuş Süresi `tof` (s) | Giriş Açısı (`°`) |
|---:|---:|---:|---:|---|---:|---:|---:|---:|
| `25"` | `0.122` | `76.2°` | `1303.3` | `1244.1 .. 1362.4` | **`±59.2`** (`±4.54%`) | `±66.3` | `0.523 s` | `-8.6°` |
| **`30"`** | `0.206` | `73.7°` | **`1314.7`** | `1255.7 .. 1373.6` | **`±58.9`** (`±4.48%`) | **`±66.0`** | `0.527 s` | `-8.8°` |
| **`40"`** | `0.404` | `67.8°` | **`1352.8`** | `1291.9 .. 1413.8` | **`±61.0`** (`±4.51%`) | **`±68.3`** | `0.503 s` | `+0.2°` |
| **`50"`** | `0.580` | `62.5°` | **`1404.5`** | `1340.0 .. 1468.9` | **`±64.4`** (`±4.59%`) | **`±72.2`** | `0.493 s` | `+2.4°` |
| **`60"`** | `0.740` | `57.7°` | **`1468.1`** | `1399.6 .. 1536.7` | **`±68.6`** (`±4.67%`) | **`±76.8`** | `0.487 s` | `+3.0°` |
| **`70"`** | `0.780` | `56.5°` | **`1490.1`** | `1428.3 .. 1551.9` | **`±61.8`** (`±4.15%`) | **`±69.2`** | `0.543 s` | `-6.6°` |
| `80"` | `0.780` | `56.5°` | `1514.9` | `1460.4 .. 1569.4` | **`±54.5`** (`±3.60%`) | `±61.0` | `0.612 s` | `-16.7°` |
| `90"` | `0.780` | `56.5°` | `1551.4` | `1502.1 .. 1600.7` | **`±49.3`** (`±3.18%`) | `±55.2` | `0.674 s` | `-23.9°` |

> **Özet Kural:** Tipik yarışma mesafelerinde (`30"–70"`) topun temiz girmesi için **`±59` ile `±69 RPM`**, fiziksel olarak dudağa vurmadan geçmesi için ise en fazla **`±66` ile `±77 RPM`** bütçeniz vardır. Üstelik `40"–50"` aralığında mesafe/hood/poz hataları da bu bütçeden yer — pratikte shooter kontrolcüsünün tek başına **`±20–25 RPM`** içinde kalması şarttır!

---

### 2) Voltaj Kompanzasyonu OLMASAYDI Pil Düşüşü Tek Başına Kaç RPM Kaybettirirdi?
Gerçek kalibre modelimizde (`kS = 0.2406`, `kV = 0.0002971 u/RPM`, 12 V-eşdeğer güç `u_eff = p · V / 12`), sabit görev oranıyla (`p = u_12 · 12 / V_hi`) beslenen açık çevrim bir teker, akü `V_hi → V_lo` düştüğünde şu kalıcı hıza iner:
$$\omega(V_{\text{lo}}) = \frac{u_{12}\cdot (V_{\text{lo}}/V_{\text{hi}}) - k_S}{k_V}, \qquad \Delta\text{RPM} = \frac{u_{12}\cdot (V_{\text{lo}}/V_{\text{hi}} - 1)}{k_V} = -\frac{(k_S + k_V \omega_{\text{tgt}})}{k_V}\cdot\frac{V_{\text{hi}} - V_{\text{lo}}}{V_{\text{hi}}}$$

| Hedef Hız | `12.5 V → 10.0 V` (`-2.5 V` tipik maç yükü) | `13.0 V → 9.5 V` (`-3.5 V` taze→ağır yük) | `12.5 V → 9.0 V` (`-3.5 V` gerçek maç dibi) | Skor Penceresine Oranı (`±64 RPM`) |
|---|---:|---:|---:|---|
| **`1200 RPM`** (`u_12 = 0.597`) | **`-402.0 RPM`** (`→ 798 RPM`) | **`-541.1 RPM`** (`→ 659 RPM`) | **`-562.8 RPM`** (`→ 637 RPM`) | **6.3× – 8.8× pencere dışı!** |
| **`1400 RPM`** (`u_12 = 0.657`) | **`-442.0 RPM`** (`→ 958 RPM`) | **`-595.0 RPM`** (`→ 805 RPM`) | **`-618.8 RPM`** (`→ 781 RPM`) | **6.9× – 9.7× pencere dışı!** |
| **`1500 RPM`** (`u_12 = 0.686`) | **`-462.0 RPM`** (`→ 1038 RPM`) | **`-621.9 RPM`** (`→ 878 RPM`) | **`-646.8 RPM`** (`→ 853 RPM`) | **7.2× – 10.1× pencere dışı!** |

> **Çarpıcı Matematik:** Açık çevrim FF'te **`0.4 V`'luk küçücük bir akü dalgalanması bile** (`12.5 → 12.1 V` @ `1400 RPM`) **`-70.7 RPM`** kaybettirir — tek başına tüm fiziksel HIVE dudağını kaçırtmaya yeter!

---

### 3) Gerçek Turnuva Maç Verileri (19 Aralık 2026) — Sağlıklı Maçlar vs Arızalı Burst

#### A) Sağlıklı Turnuva Maçları (Q2, Q8, Q14 Oto, Q20, Q25 — `FSA_QUAD25` + 50 ms Ham FF-Only)
Kaynaklar: `veri/matches.json` ve ilgili `veri/2026-12-19_*/zaganos/runs/*.csv` ham maç kayıtları.

| Maç | Toplam Atış (Oto + TeleOp) | Maç İçi Ortalama `ΔRPM` (`matches.json`) | Atış Başı Ortalama `drop` (RPM) | En Düşük Ham Akü (`min_bat_raw`) | Ready İken Steady `ΔRPM` (ort ± std) | Pencere Kullanımı (`±64 RPM` içi) |
|---|---:|---:|---:|---:|---:|---|
| **Qual 2 (Maç 1)** | `22` (`4 + 18`) | **`-10.7 RPM`** | `101.1 RPM` | **`9.04 V`** | `-1.0 ± 9.2 RPM` (TeleOp) | **%16.7** (53+ RPM pay!) |
| **Qual 8 (Maç 2 · WIN)** | `35` (`10 + 25`) | **`-2.6 RPM`** | `110.1 RPM` | **`8.88 V`** (Oto) / `9.64 V` | `-1.2 ± 8.4 RPM` (TeleOp) | **%4.1** (61+ RPM pay!) |
| **Qual 14 (Maç 3 · Oto)** | `11` (`11 + 0*`) | **`-0.5 RPM`** | `114.7 RPM` | **`9.09 V`** (Oto) | `+2.2 ± 9.2 RPM` (Oto) | **%0.8** (tam merkez!) |
| **Qual 20 (Maç 4)** | `31` (`10 + 21`) | **`-7.0 RPM`** (`Oto -10.1 / TeleOp -5.6`) | `101.7 RPM` | **`8.67 V`** (Oto) / `9.33 V` | `-1.3 ± 8.1 RPM` (TeleOp) | **%10.9** (57+ RPM pay!) |
| **Qual 25 (Maç 5)** | `27` (`10 + 17`) | **`-9.2 RPM`** (`Oto -13.1 / TeleOp -6.9`) | `99.4 RPM` | **`8.56 V`** (Oto) / `9.43 V` | `-4.7 ± 7.7 RPM` (TeleOp) | **%14.4** (55+ RPM pay!) |
| **Toplam Sağlıklı Maçlar** | **`126 atış`** | **`-0.5 .. -10.7 RPM`** | **`99–115 RPM`** | **`8.56 – 9.09 V`** | **`-1.0 .. -4.7 RPM`** | **< %17 pencere kullanımı** |

*\*Q14 TeleOp'ta `t=2.5 s`'de mekanik feeder sıkışması nedeniyle atış yapılamadı; Oto'da 11/11 sağlıklı çalıştı.*

#### B) Arızalı / Tek-Motor Burst Örneği (`veri/diag_1715/20261219-081240-MAVI_TeleOp.csv` & `shots-20261219.csv`)
Playoff öncesi GT2 kayış/motor tork kaybı sonrası yapılan test serisinde (`081240`, `run=5`), **aynı fiziksel pencerenin ihlali canlı olarak kanıtlandı**:

| Burst # & Zaman | Mesafe `d` (`±RPM` dudak sınırı) | Top 1 Temas `ΔRPM` | Top 2 Temas `ΔRPM` | Top 3 Temas `ΔRPM` | Fiziksel Sonuç & Neden |
|---|---|---|---|---|---|
| Burst 1 (`t=23.25–24.57s`) | `39.4"` (`±68 RPM`) | **`+3.0 RPM`** (`1350/1347`) | **`-118.0 RPM`** (`1229/1347`, `+0.47s`) | `+14.0 RPM` (`+0.85s` gecikme) | Top 1 **GİRDİ**; Top 2 dudak sınırının `50 RPM` altında **KISA DÜŞTÜ**; Top 3 `0.85s` bekleyince toparladı. |
| Burst 2 (`t=40.27–40.95s`) | `45.0"` (`±70 RPM`) | **`0.0 RPM`** (`1376/1376`) | **`-112.0 RPM`** (`1264/1376`, `+0.43s`) | **`-119.0 RPM`** (`1257/1376`, `+0.25s`) | Top 1 **GİRDİ**; Top 2 & 3 tek motor `p=1.00`'da tork yetmeyip **`-112..-119 RPM`** ile **KISA DÜŞTÜ**. |
| Burst 3 (`t=91.16–91.61s`) | `39.0"` (`±68 RPM`) | **`-10.0 RPM`** (`1336/1346`) | **`-134.0 RPM`** (`1212/1346`, `+0.45s`) | — | Top 1 **GİRDİ** (`-10 RPM`); Top 2 **`-134 RPM`** (sınırın 2× dışı!) **KISA DÜŞTÜ**. |
| Burst 4 (`t=117.90–118.37s`) | `47.5"` (`±71 RPM`) | `-19.0 RPM` (`1370/1389`) | **`-155.0 RPM`** (`1234/1389`, `+0.47s`) | — | Top 1 içte; Top 2 **`-155 RPM`** (`2.2×` sınır dışı!) ağır kısa düşüş. |

> **Özet Kanıt:** Tek motor yükü altında `pow = 1.00` tavanına yapışsa bile her topun çektiği **`171–221 RPM`** enerjiyi `0.45 s` içinde geri koyamadı; 1. toplar **`-10..+3 RPM`** ile girerken 2./3. toplar **`-112..-155 RPM`**'de kalarak M7 fizik modelinin öngördüğü `±68–71 RPM` sınırının 1.6–2.2× dışına düştü.

---

## A.4 Yaşadığımız Shooter Zorlukları & Dürüst Mühendislik Dersleri

### Ders 1: SDK 250 ms Voltaj Önbelleği ve Tam `12/V` Kompanzasyon Tuzağı (`VOLTAGE_COMP.md`)
Çoğu FTC ekibi ya voltaj kompanzasyonu yapmaz, ya FTC SDK'nın yavaş (~250 ms) voltaj okumasını kullanır, ya da tüm PID çıkışını `12/V` ile çarpar. Ölçülen tesiste (`τ = 0.736 s, dead = 0.118 s`) yaptığımız **8 yöntem × 5 senaryo** `MatchDesk` simülasyonu her üç tuzağı sayısal olarak ortaya koydu:

| Simülasyon Senaryosu (`VOLTAGE_COMP.md`) | Kompanzasyonsuz (`OFF`) | 250 ms Cache / 0.56 s LPF | Snapshot (`YaoMing-254`) | Tam `FF+PI` (`12/V`) | **50 ms Ham FF-Only (`[9..14V]`, Seçilen)** |
|---|---|---|---|---|---|
| **68 s Gerçek TeleOp Sürüş (`10.45–12.52 V`)** (std / maks `\|e\|`) | `14.36` / `82.7 RPM` | — | — | — | **`4.10` / `20.0 RPM`** (`-71%` std!) |
| **`1.8 V` Şasi Yük Darbesi (`0.35 s`)** (düşüş / geri tepme) | `-76.0` / `+24.3 RPM` | **`+80.1`** (250ms) / **`+37.1`** (LPF) | — | — | **`-7.1` / `+8.8 RPM`** (`-91%` dip!) |
| **`TEST 3c` Besleme Yükü** (düşüş / atış sonrası aşım) | `-32.9` / `+36.3 RPM` | — | `-32.1` / **`+50.1 RPM`** | `+32.1 RPM` *(düşük V'de P şişti!)* | **`-9.5` / `+26.4 RPM`** |
| **3-Top Seri Atış (`0.35 s` aralık)** (top başına hata) | `-12.7 / -13.5 / -10.0` | — | — | — | **`+5.9 / -3.6 / +3.2 RPM`** |

- **Neden 250 ms / LPF patladı?** Yük kalkıp pil geri sıçradığında gecikmeli okuma hâlâ düşük voltaj gördüğü için motora fazladan güç bastı (`+80.1 RPM` rebound!).
- **Neden Tam `FF+PI` kaybetti?** `10.6 V`'ta `kP`'yi `12/10.6 = 1.13×` şişirerek faz payını yedi ve düşük pilde spin-up aşımını `+30.4 → +41.0 RPM`'e çıkardı.
- **Neden 50 ms Ham FF-Only kazandı?** Tekerin `0.64–0.74 s` mekanik ataleti `±0.12 V` sensör gürültüsünü doğal filtrelerken, yük çökmeleri sıfır faz gecikmesiyle iptal edilir ve kapalı çevrim kararlılık payı voltajdan bağımsız kalır.

### Ders 2: `53 ms` Ölü Zaman + `28 ms` LPF Faz Gecikmesi + 14–17 Hz 1× Enkoder Salınımı
- Küçük basamaklarda 1× enkoder gürültüsü (`14.2–17.6 Hz`, `4.8–10.2 RPM` genlik) ölü zaman başlangıcını gömdü (`14 Ara` küçük adım `L` kestirimi `96–118 ms` ile fazla çıktı). Çözüm: Stage 2'ye yüksek SNR'lı **`u = 0.90` darbe** (`L = 51–53 ms, b0 = 3350–4463`) eklendi ve `28 ms` zaman-bazlı LPF'nin faz gecikmesi doğrudan öngörücüye (`L_eff = L + τ_f = 81 ms`) dahil edildi.
- 16 Aralık'ta `shooter2` kasnak aşınmasıyla yük `+0.025..+0.046 u` arttığında, nominal FSA modelinin bu ekstra yükü bilmediği için `+30 RPM` hızlanma öngörüp gerçek `-30.5..-32.8 RPM` hatayı `kI`'den gizlediği kanıtlandı (`164/164`, `216/216`, `174/174` örnek). `distU` bozucu teriminin `predictRpm()` içine eklenmesi bu kalıcı ofseti sıfırladı.

### Ders 3 (CHIEF DELPHI ALTIN MADENİ) — Model-Uyumsuzluğu Uyarısı: Playoff Kayış Atma Olayı (`080237`)
> **Dürüst Mühendislik Gerçeği:** Model-bazlı öngörücüler (FSA, Smith, MPC) tesis modeli doğruyken klasik PID'i ezer — **ama mekanik arıza tesis dinamiğini yarıya düşürdüğünde en tehlikeli başarısızlık modunu üretirler.**

19 Aralık Playoff'lar öncesi (`veri/diag_1703/20261219-080237-MAVI_TeleOp.csv`) GT2 kayış atıp sistem 2 motordan **tek motor yüküne** düştüğünde, `Shooter.java` hâlâ 2-motor modeliyle (`b0 = 4462.5 RPM/(u·s)`, `L_eff = 81 ms`) çalışıyordu:
- **Mekanizma (Overshoot Halüsinasyonu):**
  - Gerçek hız `1344–1357 RPM` (`target = 1404 RPM`, yani **`-47..-60 RPM` EKSİK!**) iken `FSA_QUAD25` tam güç `pow = 1.000` bastı.
  - Sadece `47–55 ms` sonra, gerçek teker tek motorla hâlâ hızlanamayıp `1329–1357 RPM`'de sürünürken, `predictRpm()` tamponda biriken `p = 1.00` komutunu 2-motor ivmesi `b0 = 4463` ile integre etti:
    $$\Delta\hat{\omega} \approx 4463 \times (1.00 - 0.658) \times 0.081 \approx +124\text{ RPM} \implies \hat{\omega}(t+81\text{ms}) \approx 1357 + 124 = 1481\text{ RPM}\; (+77\text{ RPM AŞIM HALÜSİNASYONU!})$$
  - Gerçek teker hâlâ `-47 RPM` eksik olmasına rağmen FSA `+77 RPM` aşım göreceğini sanıp **`pow = 0.000`** kesti!
  - `50 ms` sonra tampon `0.000` ile dolunca bu kez düşüş öngörüp tekrar **`pow = 1.000`** bastı!
- **Ham Log Kanıtı (`20261219-080237-MAVI_TeleOp.csv`, `1016` aktif satır):**
  - `pow ≥ 0.98`: **`400` satır (`%39.4`)** · `pow ≤ 0.02`: **`26` satır (`%2.6`)**
  - **`56` yarı-çevrim (`~28` tam `1.00 ↔ 0.00` darbe döngüsü)**; en yoğun 2 saniyede (`t = 15.27–17.27 s`) **`22` geçiş (`~5.5 Hz` bang-bang limit cycle!)**.
  - Somut zaman kesiti: `t=16.432s` (`err=-60`, `pow=1.000`) → `16.479s` (`err=-75`, `pow=0.111`) → `16.537s` (`err=-68`, `pow=1.000`) → `16.592s` (`err=-47`, `pow=0.000`) → `16.650s` (`err=-27`, `pow=1.000`) → `16.722s` (`err=-10`, `pow=0.000`).
- **Önerilen Fallback / Dayanıklılık Mimarisi:**
  1. **Canlı Öngörü Artığı İzleyici (Model-Mismatch Detector):** `81 ms` önce tahmin edilen $\hat{\omega}(t)$ ile şu an ölçülen $\omega(t)$ arasındaki artık $|r(t)| = |\hat{\omega}_{\text{prev}} - \omega(t)|$ sürekli `> 40 RPM` ve `pow > 0.90` iken ölçülen ivme `0.6 × b0`'ın altındaysa **otomatik olarak `deadTimeSec = 0` (veya `b0` adaptif ölçekleme + düz PI fallback)** moduna geç.
  2. **Maç Öncesi 3 Saniyelik Stage 0 (`MOTOR`) Kontrolü:** Her maç öncesi `m2/m1` oranını tek tuşla ölçmek gevşeyen kayışı sahaya çıkmadan yakalar (`0.74` → `1.00` kanıtı).

---

# BÖLÜM B · TURRET KONTROL SİSTEMİ KARŞILAŞTIRMASI

## B.1 Donanım Gerçeği ve Bizim Son Algoritmamız (`simple/Turret.java`)

### Fiziksel Donanım ve Ölçülen Doğrusal Olmayan Fizik
- **Tahrik:** 2× SWYFT sürekli dönüşlü (CR) servo (`turret1`, `turret2`), tek ara dişliyi birlikte sürer (12 Ara'da 48T/32T tork redüksiyonu + 42T→230T taret çemberi).
- **Sensör:** REV Through Bore enkoderi (`8192 × 230 / 42 / 360 = 124.61 tick/°`, donanım kuadratür port `m3`, yazılımsal hız türevi çünkü Control Hub dahili hız alanı `~260 °/s` üstünde 16-bit taşar) + salt-okuma manyetik switch (`TurretSwitch`, CH Dijital 0).
- **Kablo Penceresi ve Atış Kapısı:** `[-200°, +200°]` (`400°` toplam çalışma alanı; erken prototipte `±235°`), atış kapısı `toleranceDeg = 2.5°` (2 ardışık döngü `|e| ≤ 2.5°` ve bağıl hız `< 40 °/s`).
- **Ölçülen Üç Sert Doğrusal Olmayan Özellik (13–18 Aralık Tunar Verisi):**
  1. **74–78 ms Saf Ölü Zaman (`td`):** 13 Ara `76 ms`, 14 Ara `77 ms`, 18 Ara `74–78 ms` (`τ = 30–34 ms`, kontrol döngüsü ort. `11.6–13.1 ms` ≈ `80 Hz`). `200 °/s` seyir hızında taret **yalnız ölü zaman boyunca `~15.2°`** yol alır!
  2. **Kalkış Uçurumu (Breakaway Stiction Cliff) & Erken Doyma:** `p = 0.052–0.058` (`+`) / `0.064–0.075` (`-`) eşiğinde hız kesintili biçimde **`0 → 58–128 °/s`** sıçrar (18 Ara `145157-ff.txt`: `p = 0.057 → 62 °/s`, `p = 0.058 → 128 °/s`, `dv/dp = +65.199`!). `p ≥ 0.340–0.400` (`satPower`) üstünde hız `±200–209 °/s` tavanına doyar. `0..50 °/s` arasında sürekli kararlı lineer bölge yoktur.
  3. **Yön Asimetrisi:** `+` (sol) kalkış gücü **`kS+ = 0.046–0.054`**, `-` (sağ) kalkış gücü **`kS- = 0.063–0.064`** (`%18–37` daha yüksek!).

### Bizim Son Kontrol Mimarimiz: Cascade + Smith Predictor + Asimetrik `RATIONAL` FF + Şasi `ω` FF + `SMITH_DOB` + `HOLD`
Eski ~8.000 satırlık 5-modlu (`COAST/TRACK/WAIT/HOLD/PID`) karmaşık kod kaldırılıp tek hatlı `simple/Turret.java` kuruldu:

1. **Sıfır-Heap 32-Slotlu Smith Durum Öngörücüsü (`L = 0.054–0.056 s`):**
   - Gerçek `(θ, v)` ölçümünden başlayarak son `54 ms` içindeki uçuş hâlindeki komutları ters `RATIONAL` hız modeli + `τ_acc = 34 ms` / `τ_brake = 29 ms` + duruşta `35 ms` stiction uyanma (`SMITH_WAKE_SEC`) ile ileri integre eder → gecikmesiz durum `(\hat{a}_p, \hat{v}_p)`.
   - Sabit hedefte iki katmanlı tek-hamle frenleme:
     - **Saf Serbest Duruş Kesmesi (`coastCut`, `coastSec = 0.083–0.084 s`):** Ölçülen serbest duruş oranından (`medyan 83.6 ms`, 10–13 duruş) `|v|·coastSec ≥ |e|` olduğu an güç `0`'a iner; taret tek seferde bandın içine kayar.
     - **Öngörülen Durma Açısı:** `a_stop = \hat{a}_p + \hat{v}_p · τ_brake`; hedef geçildiğinde güç kesilir, sıfır salınım.
2. **Dış Konum Döngüsü + Şasi Dönüş FF (`Robot.turretTurnFF`) + Dişli-Güvenli İvme Sınırlayıcı:**
   - Dış döngü: `posKP = 14.0 s⁻¹`, `maxVelDegS = 190 °/s`, `accelDegS2 = 640–720 °/s²` (dişli kırmayı önler; frenleme yönünde asla geciktirilmez), `approachVMinDegS = 50 °/s` (CR servo sürünme/takılma bölgesinden kaçınır).
   - Hareketli hedefte şasi açısal hızı + hedef kerteriz değişimi doğrudan `setTargetVelocity(fv)` ile dış döngüye beslenir.
3. **İç Hız Döngüsü — Yönlü `RATIONAL` FF + Muhafazakâr `velKP`:**
   $$p_{\text{FF}}^{\pm}(v) = k_S^{\pm} + \frac{k^{\pm} \cdot v}{V_{\text{sat}}^{\pm} - v}$$
   - 18 Aralık canlı kalibrasyon (`Turret.java`): `+` yön: `kS+ = 0.052`, `k+ = 0.0119`, `Vsat+ = 209.1 °/s`; `-` yön: `kS- = 0.064`, `k- = 0.0136`, `Vsat- = 210.1 °/s`; `velKP = 0.00035–0.00043` (`velKI = velKD = 0`).
4. **Doyma-Güvenli Bozucu Gözleyicisi (`SMITH_DOB`, varsayılan aktif, `gain = 0.30`):**
   - Yalnız `|u_del| < 0.85·satPower` ve `≥ 65 ms` kararlı itişte güncellenir (tepe hızdaki pil düşüşünü sürtünme sanmaz).
   - **Anti-Hallucination Kapısı (16 Ara):** `> 120 ms` itişe rağmen `|v| < 5 °/s` ise `predictState()` sanal hareket uydurmayı bırakıp gerçek `(θ, v)` döndürür ve `dobStic` takviyesini `+0.065`'e kadar kademeli artırır.
5. **Histerezisli `HOLD` Bandı (`0.75×` giriş / `0.96×` çıkış = `1.88° / 2.40°`):** Hedef durgunken ve `|v| < 20 °/s` iken güç tamamen `0` kesilir ("tık-tık" tıklama/dişli aşınması sıfır), `2.40°` (`< 2.50°` atış kapısı) aşılırsa yeniden devreye girer.
6. **`±200°` Kablo Sarma Optimizasyonu (`aimDeg`) + 2-Kademeli `STALL/LATCH` + `WATCH/HOME`:**
   - Mevcut hedefe en yakın eşdeğer açıyı seçer; pencere ucunu `≤ 20°` geçiyorsa kenarda bekler (gereksiz `360°` tur atmaz), `> 20°` geçince diğer eşdeğerine döner.
   - Stall guard: `kS + 0.05` üstü güçte `0.4 s` boyunca `|v| < 5 °/s` → `1.0 s` dinlenme; `1°` içinde ikinci tekrar → **LATCH (kilitli OFF)**.
   - **5-Aşamalı Otomatik `TEST 2 - Turret tunar` (`TurretTunarCore.java`):** `SERVO` (tek servo `turret1`/`turret2` yön & hız oranı `s2/s1 = 1.12`) → `FF` (adaptif ikili arama + 6 tur sıkılaştırma + LOOCV + FOPDT) → `VEL` (`velKP` taraması + 10–13 saf serbest duruş) → `POS` (`posKP × decel` `±30°..±180°`) → `SHOOTER` (1200 RPM etkileşim doğrulaması).

---

## B.2 Sayısal Karşılaştırma: Bizim Taret vs Standart FTC Yöntemleri

### 1) Kontrol Mimarisi Karşılaştırma Matrisi

| Kontrol Mimarisi | 74–78 ms Ölü Zaman + CR Servo Uçurumu Altında Davranış | Ölçülen / Simüle Kanıt |
|---|---|---|
| **Standart `P` / `PID` (FF yok)** | `kS+ = 0.052 / kS- = 0.064` ölü bandında küçük hatada taret hiç kıpırdamaz (kalıcı `±2–5°` statik hata); `kP` artırılırsa `0 → 119 °/s` stiction sıçraması + `76 ms` ölü zaman (`~15°` kör gidiş) yüzünden hedef etrafında sürekli salınıma (**limit cycle**) ve dişli kıran "tık-tık" vuruntusuna girer. | Erken 5-modlu PID prototipinde 4 Aralık'ta **2 kez mekanik taret kırılması** + hedef avı (hunting). |
| **`PID + Simetrik FF` (Sabit `kS`, `velKP = 0`, Şasi `ω` FF Yok)** | Yön asimetrisi (`0.052` vs `0.064`, `%23` fark) yüzünden bir yönde aşım, diğer yönde (`-` yön!) yerleşememe yaşanır. Şasi `ω` FF olmadan `150 °/s` dönüşte `10.55°`, `300 °/s` dönüşte `42.35°` geride kalır. `velKP = 0` iken hız takip hatası yüksek ve küçük/büyük adımlarda yerleşme düşüktür. | `15 Ara` `SimBasit` taraması (6.000 deneme): `velKP = 0` → küçük adım `29–30/36`, park adımı `27–42/48`, `30 °/s` takip RMS **`4.59°–4.61°`**. `turret_lab` (10 Ara): FF'siz `150 °/s` hata `10.55°`, `300 °/s` `42.35°`. `15 Ara` POS: `posKP=6/10`'da `-` yön adımlarının tamamı 3 s'de yerleşemedi (`NO`). |
| **`CASCADE` + Asimetrik FF + `velKP` (Smith Yok)** | İç hız döngüsü `velKP = 0.00035–0.00043` ile hız RMS'ini **`%22–29`** düşürür (`47.2 → 33.5 °/s` 13 Ara; `40.6 → 31.6 °/s` 18 Ara). Ancak `76 ms` ölü zamanı modellemediği için durma kararında muhafazakâr kalır veya fren eğrisi değişikliklerine duyarlıdır. | `13 Ara` VEL: `velKP=0` RMS `47.2` → `0.00043` RMS **`33.5 °/s` (`-29%`)**; `18 Ara` VEL: `40.6 → 31.6 °/s` (**`-22%`**), güç titreşimi yalnız `dP = 0.003`. |
| **Bizim `SMITH_DOB` + Asimetrik `RATIONAL` FF + Şasi `ω` FF + `HOLD`** | Ölü zamanı doğrudan entegre ederek `170°–217°` dönüşlerde bile **`0.00°–0.05°`** aşımla tek hamlede durur; `velKP = 0.00035` ile küçük & park adımlarında **`36/36` ve `48/48` (%100)** yerleşme ve `30 °/s` takipte **`2.56°–3.27°` RMS** (`%30–45` iyileşme) sağlar; maçta atış anı hatası **`0.97°–1.34°`**'dir. | Aşağıdaki canlı tunar, `SimBasit` ve turnuva maç tabloları. |

---

### 2) Canlı Tunar & `SimBasit` Sayısal Kanıtları

#### A) `velKP` ve FF Modeli Etkisi (`SimBasit` 6.000 Deneme + Canlı Robot VEL Koşuları)
Kaynaklar: `analiz/2026-12-15/taret.md`, `veri/2026-12-18_235613/zaganos/turret_tunar/20261218-145313-vel.txt`, `20261213-105139-ff.txt`.

| Konfigürasyon | Küçük Adım (`±3/5/10°`) Yerleşme | Park Adımı (`±30..120°`) Yerleşme | `10 °/s` Takip RMS | `30 °/s` Takip RMS | Canlı Robot VEL Hız RMS (13 Ara / 18 Ara) |
|---|---:|---:|---:|---:|---|
| `TABLE` + `velKP = 0` | `30 / 36` (`%83`) | `27 / 48` (`%56`) | `1.77°` | `4.61°` | `47.2` / `40.6 °/s` (`dP = 0.000`) |
| `RATIONAL` + `velKP = 0` | `29 / 36` (`%81`) | `42 / 48` (`%88`) | `1.78°` | `4.59°` | — |
| **`TABLE` + `velKP = 0.00035`** | **`36 / 36` (`%100`)** | **`48 / 48` (`%100`)** | `1.98°` | **`2.56°`** (`-44%`) | **`31.6 °/s`** (18 Ara, `velKP=0.00041`, `dP=0.003`) |
| **`RATIONAL` + `velKP = 0.00035`** | **`36 / 36` (`%100`)** | **`48 / 48` (`%100`)** | `1.86°` | **`3.27°`** (`-29%`) | **`33.5 °/s`** (13 Ara, `velKP=0.00043`, `-29%`) |

*(Not: Şasi `omega` ileri beslemesi (`turretTurnFF`) canlı TurretLab testinde `150 °/s` şasi dönüş hatasını `10.55° → 9.37°`, `300 °/s` hatasını `42.35° → 38.45°` düşürdü; `85°` yaklaşım kaması dışındayken sürekli izleme açık bırakılarak (`0fc20d1`) kamaya geri girişteki taret hatası **`145° → 2.8°`** indirildi.)*

#### B) Canlı Robot Büyük Adım Performansı (13 Ara `SMITH RAT` + 18 Ara `posKP = 14.0`)
Kaynaklar: `veri/live-20261213-v5/20261213-110653-live.csv` (`12.6 V`), `veri/2026-12-18_235613/zaganos/turret_tunar/20261218-145401-pos.txt`.

| Test Seti & Adım | Yerleşme Süresi (`settle_s`) | **Aşım (`overshoot`)** | Son Hata (`final_err`) | Tepe Hız (`°/s`) |
|---|---:|---:|---:|---:|
| 13 Ara · `+78.6° → +90.0°` (`+11.4°`) | **`0.372 s`** | **`0.00°`** | `+1.56°` | `170 °/s` |
| 13 Ara · `-1.8° → -45.0°` (`-43.2°`) | **`0.595 s`** | `0.14°` | `-0.57°` | `150 °/s` |
| 13 Ara · `-43.2° → +90.0°` (`+133.2°`) | **`0.830 s`** | **`0.00°`** | `+2.25°` | `193 °/s` |
| 13 Ara · `+87.2° → -90.0°` (`-177.2°`) | **`1.096 s`** | **`0.00°`** | `-1.51°` | `191 °/s` |
| 13 Ara · `+127.2° → -90.0°` (`-217.2°`) | **`1.229 s`** | **`0.05°`** | `-0.46°` | `195 °/s` |
| 18 Ara Final (`posKP=14.0`, 8 adım ort. `±25°..±180°`) | **Ort. `0.95 s`** (`±180°`: `1.21 s`) | **Maks `0.5°`** (`6/8` adım `0.0°`!) | `8/8` yerleşti (`0` unsettled) | `~183–200 °/s` |

---

### 3) Gerçek Turnuva Maçları & Hareketli Atış (SOTM) Taret Performansı
Kaynaklar: `veri/matches.json`, `veri/2026-12-19_*/zaganos/runs/*.csv`, `veri/lead-20261217/runs/20261217-074541-MAVI_TeleOp.csv`.

| Maç / Test | Atış Sayısı | **Atış Anı `\|turret_err\|` Ort. / Medyan** | Seyir Hızı (`\|err\|>30°` medyan / p90) | Taret Tepe Hız | Not |
|---|---:|---|---:|---:|---|
| **Qual 2 (Maç 1)** (Oto / TeleOp) | `4 / 18` | `1.86° / 1.39°` *(medyan)* | `160 / 189 °/s` | `239 °/s` | `0` turret stall |
| **Qual 8 (Maç 2 · WIN)** (Oto / TeleOp) | `10 / 25` | **`1.00°`** (med `0.69°`) / **`1.15°`** (med `1.13°`) | `150 / 181 °/s` | `214 °/s` | `1×` stall (`+73.7°`) |
| **Qual 14 (Maç 3 · Oto)** | `11` | **`1.25°`** (med `1.14°`, maks `2.25°`) | `160 / 175 °/s` | `192 °/s` | `0` stall, 11/11 kapı içi |
| **Qual 20 (Maç 4)** (Oto / TeleOp) | `10 / 21` | **`1.27°`** / **`0.99°`** (med `0.91°`, topl. **`1.08°`**) | **`162 / 185 °/s`** | `227 °/s` | `1×` stall (`+11.5°`) |
| **Qual 25 (Maç 5)** (Oto / TeleOp) | `10 / 17` | **`0.97°`** (med `0.93°`) / **`1.34°`** (med `1.22°`) | **`157 / 182 °/s`** | `228 °/s` | `2×` stall (`+12.6°/+13.6°`, `hood=0.10`) |
| **17 Ara SOTM Testi (`lead-20261217`)** | `13` (`3` hareketli) | Tümü: `1.16°` (med `0.78°`) · **Hareketli (`5.9–13.1 in/s`): `0.45°` ort. (`0.69°` maks!)** | — | — | `M7` 3D SOTM + `omega` FF doğrulaması |
| **16 Ara Yıldızlı 4/4 Uzak Burst (`47.6"`)** | `4` (`1.20 s`) | **`-0.21° .. -0.29°`** (`0.08°` yayılım!) | — | — | `yildizli-20261216-4de4-uzak` |

---

## B.3 Kaç Derece Taret Hatası Top Kaçırtır?

HIVE ağzının yatay genişliği **`20.0 in`** (`halfMouth = 10.0 in`), top yarıçapı **`r = 1.4 in`** (`2.8 in` çap), güvenli kenar payı **`margin = 2.0 in`** (`FieldGeom.java`, `04_shot_engine.tex`). Ağız normaline `φ` yaklaşım açısıyla atıldığında etkin yarı-genişlik `halfMouth·cos(φ)` daralır:
$$\theta_{\text{max}}(d,\phi) = \operatorname{atan2}\!\Bigl(10.0\cos\phi - r_{\text{pay}},\; d\Bigr)$$

| Mesafe `d` (in) | **Tam Karşıdan (`φ = 0°`) Fiziksel Kenar (`8.6"`)** | **Tam Karşıdan (`φ = 0°`) Güvenli Pay (`8.0"`)** | **`φ = 30°` Eğik Yaklaşım (`7.26"`)** | **`φ = 45°` Eğik Yaklaşım (`5.67"`)** | **`φ = 60°` Keskin Yan (`3.60"`)** | Bizim Maç `\|turret_err\|` (`1.0°–1.3°`) vs `φ = 45°` Sınırı |
|---:|---:|---:|---:|---:|---:|---|
| `25"` | `±18.98°` | `±17.74°` | `±16.19°` | `±12.78°` | `±8.19°` | **10× pay** |
| **`30"`** | **`±16.00°`** | **`±14.93°`** | `±13.60°` | **`±10.70°`** | `±6.84°` | **8.5× pay** |
| **`40"`** | **`±12.13°`** | **`±11.31°`** | `±10.29°` | **`±8.07°`** | `±5.14°` | **6.5× pay** |
| **`50"`** | **`±9.76°`** | **`±9.09°`** | `±8.26°` | **`±6.47°`** | `±4.12°` | **5.2× pay** |
| **`60"`** | **`±8.16°`** | **`±7.59°`** | `±6.90°` | **`±5.40°`** | `±3.43°` | **4.3× pay** |
| **`70"`** | **`±7.00°`** | **`±6.52°`** | `±5.92°` | **`±4.63°`** | `±2.94°` | **3.7× pay** |
| `80"` | `±6.14°` | `±5.71°` | `±5.19°` | `±4.05°` | `±2.58°` | **3.2× pay** |

> **Mühendislik Yorumu:** `50"–60"` mesafede ve `45°–60°` eğik yaklaşımda toplam yanal açı bütçesi **`±3.4°..±6.5°`**'ye kadar daralır; Pinpoint poz/heading hatası (`1°–2°`) ve top çıkış sapması düşüldüğünde taret kontrolcüsüne kalan gerçek pay **`±2.5°`**'dir (`Turret.toleranceDeg = 2.5°` seçiminin fiziksel temeli budur). Standart PID'in `±3–5°` salınımı veya FF'siz şasi dönüş gecikmesi (`10°+`) `50"–60"` mesafede doğrudan yan direğe vururken, bizim **`0.97°–1.34°`** maç ortalamamız `±2.5°` kapısının tam ortasında kalır.

---

## B.4 Yaşadığımız Turret Zorlukları & Dürüst Mühendislik Dersleri

### Ders 1: CR Servo Ölü Bölgesi + Yön Asimetrisi + Düşük Hızda Smith Halüsinasyonu
- SWYFT CR servolar `p = 0.052` (`+`) ve `0.064` (`-`) altında sıfır hareket üretip eşiği geçer geçmez `60–128 °/s`'ye fırlar. 15–16 Aralık'ta küçük düzeltmelerde `vel_cmd < 50 °/s` istendiğinde servo stiction'da takılırken Smith öngörücüsü `u > kS` gördüğü için hareket ettiğini sanıp gücü erken kesiyordu (`15 Ara` `POS`: `-` yön adımlarının tamamı başarısız).
- **Kalıcı Çözüm:** `ControlMode.SMITH_DOB` varsayılan yapıldı, `approachVMinDegS = 50.0 °/s` tabanı eklendi ve `> 120 ms` itişte `|v| < 5 °/s` kalınırsa gerçek `(θ, v)` döndüren **anti-hallucination kapısı** + `dobStic` takviyesi (`0.065`'e kadar) konuldu. 18 Aralık'ta `8/8` çift-yön adımın tamamı yerleşti (`0` unsettled).

### Ders 2: Manyetik Switch Gürültüsü (`CORRECT` → `WATCH`) ve APK Atınca Sıfır Silinmesi
- 10 Aralık 16 dakikalık maç verisinde manyetik switch ON kenarları **`±2.4°`** saçıldı (her geçişte sıfıra `2.7°` — yani `±2.5°` atış kapısından BÜYÜK — gürültü yazıyordu!), oysa Through Bore enkoderinin 560 s boyunca gerçek kayması **`< 1°`** idi.
- **Karar:** Otomatik switch düzeltmesi (`CORRECT`) iptal edilip salt-okuma **`SwitchMode.WATCH`** moduna alındı (`> 20°` sapmada yalnızca `SIFIR YANLIS?` uyarısı). Ek olarak REV Control Hub'a APK yüklemek / RC uygulamasını yeniden başlatmak `STOP_AND_RESET` veya hafızadaki `zeroTicks`'i sıfırladığından, saha prosedürüne `INIT` ekranı `movedSinceZeroDeg()` uyarısı (`> 1.0°`) ve motorlu çift-yön `HOME` (`hood ≥ 0.35` güvenlik yükseltmeli) eklendi.

### Ders 3 (SAHA ADLİ TIP BULGUSU): `hood = 0.10` İken `+11.5°..+22.8°` Mekanik Kablo Takılması & `clearLatch()` Eksikliği
19 Aralık turnuva maçlarının tamamı (`Practice 1–2`, `Q2, Q8, Q14, Q20, Q25`, `Playoff M4–M6`) otomatik taranarak **tüm `turret_stalled == 1` olayları** çıkarıldı:

| Maç | Zaman (`t_s`) | Taret Açısı | Hedef Açı | İtiş Yönü & Güç | `hood_pos` | Güç Kesilince Açı (`+0.3s`) | **Yay Gibi Geri Sekme** |
|---|---:|---:|---:|---|---:|---:|---:|
| Practice 1 TeleOp | `19.09 s` | **`+19.46°`** | `+86.0°` | **`+`** (`+0.091`) | **`0.100`** | `+16.14°` | **`-3.32°`** |
| Practice 2 TeleOp | `2.55 s` | **`+22.41°`** | `+98.0°` | **`+`** (`+0.184`) | **`0.100`** | `+19.44°` | **`-2.97°`** |
| Practice 2 TeleOp | `4.54 s` | **`+22.67°`** | `+83.3°` | **`+`** (`+0.212`) | **`0.100`** | `+19.74°` | **`-2.93°`** |
| Practice 2 TeleOp | `6.25 s` | **`+22.84°`** | `+83.5°` | **`+`** (`+0.212`) | **`0.100`** | `+20.22°` | **`-2.62°`** |
| Practice 2 TeleOp | `100.51 s` | **`+21.59°`** | `+152.6°` | **`+`** (`+0.099`) | `0.379` | `+17.41°` | **`-4.18°`** |
| Qual 8 TeleOp | `27.59 s` | `+73.74°` | `+173.8°` | **`+`** (`+0.230`) | `0.500` | `+71.81°` | `-1.93°` |
| Qual 20 TeleOp | `46.30 s` | **`+11.52°`** | `+165.5°` | **`+`** (`+0.187`) | `0.660` | `+11.47°` | `-0.05°` |
| Qual 25 TeleOp | `50.20 s` | **`+12.61°`** | `+128.1°` | **`+`** (`+0.203`) | **`0.100`** | `+8.80°` | **`-3.81°`** |
| Qual 25 TeleOp | `52.07 s` | **`+13.55°`** | `+171.4°` | **`+`** (`+0.210`) | **`0.100`** | `+9.08°` | **`-4.47°`** |
| Playoff M5 TeleOp | `48.38 s` | `+48.52°` | `+89.1°` | **`+`** (`+0.118`) | `0.769` | `+45.49°` | **`-3.03°`** |
| Playoff M5 TeleOp | `50.31 s` | `+47.80°` | `+124.0°` | **`+`** (`+0.192`) | `0.620` | `+44.63°` | **`-3.17°`** |

- **Kusursuz Kanıt:** Practice + Quals boyunca **`9/9`**, tüm turnuvada **`11/11` (%100)** stall olayı **YALNIZCA `+` yönünde** gerçekleşti (**`-` yönünde `0/11`!**).
- **Kablo Takılması İmzası:** Özellikle `hood = 0.100` (en kapalı/aşağı konum) iken `+11.5°..+22.8°` bölgesinde kablo demeti/hood mekanizması sıkıştı; stall guard gücü kestiği anda taret **`-2.6°` ile `-4.5°` geriye yay gibi sekti**!
- **Yazılım Keşfi (`clearLatch()` Eksikliği):** `Robot.clearTurretStall()` (`Robot.java:514`, `turret.clearLatch()` çağırır) yalnızca test OpMode'u `ShotTableTuner.java:242`'de (`gp1Back`) bağlıydı; **`MainTeleOp.java`'da hiçbir tuşa bağlı değildi!** Taret bir kez kilitlendiğinde sürücünün tek tuşla latch temizleme imkânı yoktu (yalnızca `UNLATCH_DEG = 3.0°` geri sekme veya `2` hedef sıçrama denemesi kurtarıyordu). Bu bulgu, hem mekanik kablo yönlendirmesi + `hood` minimum park yüksekliği (`≥ 0.35`) hem de `MainTeleOp`'a sürücü latch-temizleme kısayolu eklenmesi gerektiğini doğrudan kanıtladı.

---

# BÖLÜM C · GRAFİKLER VE HAM LOG ENVANTERİ (`boobuzz.tunapro.xyz/docs/` & Chief Delphi)

Aşağıdaki tabloda ilgili grafiklerin üretildiği ham turnuva/tuner kayıt adları listelenmiştir; bu deponun `shooter/data/`, `turret/data/` ve `shot-engine/data/` klasörlerinde bunlardan türetilmiş temizlenmiş CSV özetleri ve `shot-engine/data/m7_shot_table.bin` yer almaktadır.

## C.1 Üretilecek Öncelikli 8 Grafik ve Veri Kaynakları

| # | Grafik Adı & Hikâyesi | Kullanılacak Veri Kaynakları (Mantıksal Yol) | Boyut | Çizilecek Sütunlar / Kesitler |
|---:|---|---|---:|---|
| **G1** | **Shooter Kontrolcü Yarışması (11 Aday · 18 Ara):** `FSA_QUAD25` vs `FSA_BANG20` vs `FSA_CRISP` vs `SIMC_PID` vs `TYREUS-LUYBEN` vs `STABLE` adım + sentetik top düşüşü | `shooter/data/shooter_tuner_11_candidates.csv`<br>`raw-logs/2026-12-18/shooter_tune/20261218-040447-tunar.csv` | `2.4 MB`<br>`7.3 KB` | Stage 5 (`VALIDATE`) zaman serileri: `rpm`, `target`, `power` (`600→1250` + `140 ms` drop) + Pareto grafiği (`recMs` vs `dropOv` vs `score`) |
| **G2** | **4-Top Canlı Seri Atış Kafa Kafaya (10.9 V + 9.19 V Düşük Pil):** Eski PI vs `FSA_FAST` vs `FSA_BANG20` vs `FSA_QUAD25` | `shooter/data/shooter_fsa_burst_waveform.csv`<br>`raw-logs/2026-12-15/fresh_merged.csv`<br>`raw-logs/2026-12-15/atislar_api.csv` | `3.7 MB`<br>`777 KB`<br>`1.2 MB`<br>`1.3 MB` | `fresh_merged.csv`: `t=415s` (`BANG20`), `t=492s` (`QUAD25`), `t=509s` (`FSA_FAST`); düşük pil `015848` (`9.19 V`, `6.2 RPM` spread) vs `020125` (`8.13 V`) |
| **G3** | **Turnuva Maç İçi `RPM & Battery Voltage` (Q8 & Q20):** `8.67–8.88 V` akü çökmesinde bile `-2.6..-7.0 RPM` kararlılığı | `shooter/data/shooter_qual_126_shots.csv`<br>`raw-logs/2026-12-19/runs/20261219-051543-KIRMIZI_TeleOp.csv`<br>`raw-logs/2026-12-19/runs/20261219-063102-MAVI_TeleOp.csv`<br>`raw-logs/2026-12-19/runs/20261219-063006-Oto_-_6_MAVI_SAG_2T_2P_SAG_PARK_.csv` | `1.9 MB`<br>`2.1 MB`<br>`438 KB` | Çift eksen: `t_s` vs `shooter_rpm`, `shooter_tgt`, `shooter_pow`, `battery_min_raw`, `just_shot` işaretçileri |
| **G4** | **Playoff Kayış Atma — FSA Halüsinasyonu (`1.00 ↔ 0.00` @ 5.5 Hz) & Tek-Motor Kısa Düşen Burst:** | `shooter/data/shooter_belt_slip_limit_cycle.csv`<br>`raw-logs/2026-12-19/playoff/20261219-080237-MAVI_TeleOp.csv`<br>`raw-logs/2026-12-19/playoff/20261219-081240-MAVI_TeleOp.csv` | `1.1 MB`<br>`3.5 MB`<br>`2.5 MB`<br>`35 KB` | `080237`: `t=15.2–17.2s` `shooter_rpm` (`-47..-75 RPM` eksik) + `shooter_pow` (`1.00↔0.00`)! `081240`: `t=40.0–41.5s` & `91.0–92.0s` 1. top (`0..-10`) vs 2./3. top (`-112..-155 RPM`) |
| **G5** | **Mesafeye Göre HIVE Skor Penceresi (`±RPM` & `±Derece`) vs Gerçek Maç Atış Dağılımı + Voltaj Düşüşü Bandı:** | `shot-engine/data/m7_shot_table.bin`<br>`shooter/data/shooter_qual_126_shots.csv`<br>`turret/data/turret_qual_and_corner_shots.csv` | `513 KB`<br>`23 KB`<br>`35 KB` | Sol: `d ∈ [25"..90"]` vs `±RPM` güvenli/dudak bandı + Q2/Q8/Q20/Q25 noktaları + `081240` kısa topları + komp. olmadan `-442 RPM` oku. Sağ: `d` vs `±°` (`φ=0°/30°/45°/60°`) + `±2.5°` kapısı + maç `\|turret_err\|` |
| **G6** | **Turret CR Servo Doğrusal Olmayan FF Eğrisi (`0→128 °/s` Uçurumu & `+`/`-` Asimetri) + 180° Sıfır-Aşım Adım Yanıtı:** | `turret/data/turret_ff_sweep.csv`<br>`turret/data/turret_step_response.csv`<br>`raw-logs/2026-12-18/turret_tunar/20261218-145157-ff.csv` | `2.1 MB`<br>`1.1 MB`<br>`3.2 KB`<br>`430 KB` | `145157-ff.csv`: güç (`p`) vs hız (`°/s`) `+` ve `-` kolları (`kS+ 0.046/0.052` vs `kS- 0.063/0.064`). `105451-pos.csv`: `+91° → -90°` adım + `coastCut` güç kesmesi |
| **G7** | **Turnuva Maçları `\|turret_err\|` Histogramı & Hareketli Atış (SOTM) Takibi:** | `turret/data/turret_qual_and_corner_shots.csv`<br>`raw-logs/2026-12-19/runs/Q2-Q8-Q20-Q25.csv`<br>`raw-logs/2026-12-17/runs/20261217-074541-MAVI_TeleOp.csv` | `1.8 MB`<br>`1.9 MB`<br>`2.1 MB`<br>`1.7 MB`<br>`5.0 MB` | Tüm Q2/Q8/Q20/Q25 atışlarında `\|turret_err\|` dağılımı + `lead-20261217` hareketli atış (`turret_tgt`, `turret_ang`, `robot_speed_ips`, `turret_fv`) |
| **G8** | **Turret Kablo Takılması Adli Tıp Grafiği (`hood=0.10`, `+12°..+23°` Yay Geri Sekmesi):** | `turret/data/turret_stall_events.csv`<br>`raw-logs/2026-12-19/runs/20261219-022348-MAVI_TeleOp.csv`<br>`raw-logs/2026-12-19/runs/20261219-070650-KIRMIZI_TeleOp.csv` | `2.1 MB`<br>`1.7 MB` | P2 `t=2.0–7.0s` (3× `+22.4..+22.8°` takılma & `-2.9°` sekme) ve Q25 `t=49.5–53.5s` (`+12.6°/+13.6°`, `hood=0.10`, `-3.8°/-4.5°` yay geri sekmesi) |

## C.2 Ek Referans & Arşiv CSV Envanteri

| Arşiv Kayıt Adı | Boyut | İçerik / Kullanım |
|---|---:|---|
| `raw-logs/2026-12-15/20261214-164533-tunar.csv` | `2.6 MB` | 11.5 V tam 6-aşama shooter tunar (DFT 1× enkoder gürültüsü + 13 aday + yüksek-SNR darbe `L=51ms`) |
| `raw-logs/2026-12-15/20261214-170820-tunar.csv` | `2.4 MB` | 13.5 V taze pil shooter tunar (sınırsız `FSA_QUAD18` `stdPow=0.376` chatter kanıtı) |
| `raw-logs/2026-12-14/20261214-050808-tunar.csv` | `1.6 MB` | 14 Ara klasik PI-only tunar (`STABLE`, `FAST`, `SIMC_BAL`, `SIMC_CRISP`, `TYREUS-LUYBEN`, `SIMC_PID`) |
| `raw-logs/2026-12-14/20261214-043741-tunar.csv` | `1.7 MB` | 14 Ara voltaj kompanzasyonsuz PI-only tunar kıyaslaması |
| `raw-logs/2026-12-09/ctl-20261209-122219/samples.csv` | `435 KB` | 9 Ara `TUNED_IMC` vs `TUNED_RELAY` vs `MATCH` erken PI sweep |
| `shot-engine/data/burst_4de4_47in.csv` | `62 KB` | `47.60"` mesafede `1.20 s` içinde 4/4 uzak burst (`-0.21°..-0.29°` taret hatası) |
| `raw-logs/2026-12-18/turret_tunar/20261218-145313-vel.csv` | `683 KB` | 18 Ara taret `velKP` taraması (`40.6 → 31.6 °/s`) + 10 saf serbest duruş (`coastSec = 83.6 ms`) |
| `raw-logs/2026-12-15/turret_tunar/20261215-133831-ff.csv` | `2.0 MB` | 15 Ara taret FF taraması (`TABLE` vs `RATIONAL` LOOCV) |
| `raw-logs/2026-12-15/turret_tunar/20261215-134315-pos.csv` | `1.7 MB` | 15 Ara taret POS taraması (`posKP = 6/10/14`, `-` yön asimetri/creep kanıtı) |
| `raw-logs/2026-12-19/runs/20261219-043753-Oto_-_9_MAVI_KOSE_SUT_PARK_SOL_PARK_.csv` | `557 KB` | Q2 Otonom (4 atış) |
| `raw-logs/2026-12-19/runs/20261219-051343-Oto_-_6_KIRMIZI_SAG_2T_2P_SAG_PARK_.csv` | `387 KB` | Q8 Otonom (10 atış, `min_bat_raw = 8.88 V`) |
| `raw-logs/2026-12-19/runs/20261219-055116-Oto_-_6_KIRMIZI_SAG_2T_2P_SAG_PARK_.csv` | `483 KB` | Q14 Otonom (11 atış, `dRPM = -0.5 RPM`) |
| `raw-logs/2026-12-19/runs/20261219-070446-Oto_-_6_KIRMIZI_SAG_2T_2P_SAG_PARK_.csv` | `463 KB` | Q25 Otonom (10 atış, `min_bat_raw = 8.56 V`) |
| `raw-logs/2026-12-19/playoff/20261219-090850-KIRMIZI_TeleOp.csv` | `2.0 MB` | Playoff M5 TeleOp (shooter kilitlenme + 2× `+` yön taret stall) |
| `raw-logs/2026-12-19/playoff/20261219-092113-KIRMIZI_TeleOp.csv` | `1.7 MB` | Playoff M6 TeleOp (kayış sonrası tavan/salınım, `pow ≥ 0.99 %46.9`) |
