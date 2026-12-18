# Turquoise-Velox IZTECH v5 — 3S 8m Depar (210 PWM+) + Motor-Güvenli Geri-Tepmesiz 1m Fren Firmware'i

**IZTECH RoboLeague — Hızlı Çizgi** kategorisi (8 m düz siyah çizgi + 1 m beyaz fren alanı, beyaz muşamba zemin) için `Turquoise-Velox` donanımı ve `MEBSTART` kumanda mantığı üzerine sıfırdan yazılmış özel sürüm.

---

## 1. Dosya Yapısı (Arduino IDE'de 5 Sekme)

`Turquoise-Velox/iztech/iztech.ino` açıldığında 5 sekme görünmelidir:
`iztech` | `Motors` | `RunControl` | `Sensors` | `UI`

---

## 2. 3S Pil ve PWM Rehberi (KRİTİK DONANIM KURALLARI)

1. **Türbin Beslemesi (HAYATİ):** 3S pil kullanırken emiş türbini **ASLA** 3S ana hattan beslenmez. Yalnızca 3S balans soketinin **2S ucuna (`GND` + `2S` = 7.4–8.4 V)** bağlayın ve kart üzerindeki **`SB1` köprüsünü AÇIK** bırakın.
2. **3S Voltaj & Isı Sınırı:**
   - 3S güvenli çalışma sınırları: 3S çalışma üst sınırı **12.4 V** (hücre başı ~4.13 V şarj); 3S koşu süresi **< 8 sn** (8 m depar zaten ~2.0–2.5 sn sürer).
   - 78M05 lineer regülatörü 3S'de 2S'ye göre ~2.2× daha fazla ısı üretir → pil takılı kalma süresini **20–25 saniyenin altında** tutup her maç/deneme arası 1–2 dk soğutun.
3. **PWM Önerisi (`BASE_VELOCITY_PWM = 150`, ARMED'de `SW2` ile `+10`):**
   - **3S'de `210 PWM` uygundur** (`~10.0 V` etkin motor gerilimi, 8 m depar `~2.0 sn`, aktif fren + 215 vakum ile fren mesafesi `~55–75 cm`).
   - Sahada mutlaka kademeli çıkın: **`150 → 180 → 200 → 210 PWM`** (`SW2` ile 3 basış = 180, 6 basış = 210).
   - `230–250 PWM` 3S'de 1 metrelik fren alanını aşma riski taşır; yalnız gerçek muşamba zeminde fren payı ölçüldükten sonra denenmelidir.

---

## 3. Çalışma Mantığı (`iztech v5` — Tam 3S Uyumlu, 210+ PWM & Motor-Güvenli Zıt-EMK İzlemeli Fren)

- **Anında Eşzamanlı Kalkış (0 ms Ön-Vakum Beklemesi):** IZTECH Hızlı Çizgi'de iki robot hakem kumandasıyla aynı anda kalktığı için `START` (30 ms teyit) geldiği anda robot beklemeden kalkar; 2S hattından beslenen türbin stiction-üstü anında kalkışla (`65 → 215 PWM`, `85 ms`) daha Başlangıç Çizgisi çıkışında (`~62 ms`) yüksek vakuma ulaşır, 3S sürüş tekerlekleri ise `34 PWM` (~1.63 V) tabanından `180 ms` rampa ile patinajsız kalkar.
- **3S'e Özel 10 Kareli (7.5 ms) Çoklu-Kare Türevli & Sakinlik-Kapılı Progresif PD (`iztech v5`):** `133013 / 133211 / 133418 / 140354 / 141604.bin` (150–210 PWM) gerçek koşularında **`%99.8–100.0` seyir verimi ve `%98.1–98.7` merkez kilidi** kanıtlandı. Merkez `KD=0.950→1.350`, `KP=0.017→0.023` ve sakinlik-kapılı `±24` merkez tavanı (`≥ 25` kare sakinlik sonrası) ile 210–250 PWM'de bile mikro-salınımsız ray gibi düz giderken eksen dışı toparlanmada tam `±80 PWM` sönümleme uygular. 3S motor ısı koruması için koşu üst sınırı `7000 ms`, başlangıç çizgi-yok koruması `500 ms` ve koyu zemin koruması `200 ms`'dir.
- **Yatay Başlangıç / Bitiş Çizgisi + Küme-Öncelikli Kanat Filtresi + Uç-Kayıp Kurtarma:** `≥ 8` sensörlü blok bar algılandığında düz kilit devreye girer; bar çıkışında iç çizgi (`S2..S13`) ayrıldığı anda kanatlar yok sayılıp iç çizgiye anında kilitlenir. Çizginin `S0..S2` veya `S13..S15` ucundan çıkması halinde aktif geri dönüş ve 60 ms karşı-kenar sıçrama koruması uygulanır.
- **Parlama ve Gölge Korumalı Dinamik Işık (`Sensors.ino`):** Spor salonu spot ışığı altında parlak beyaz muşambada kontrast %55 düşse bile siyah çizgiyi kaybetmez; `DYNAMIC_MIN_PEAK = 112`, `DYNAMIC_MIN_CONTRAST = 85`, `AMBIENT_PEAK_TRACK_MIN = 170` ve geniş zayıf gölge filtresi (`DYNAMIC_WEAK_MAX_SENSORS = 5`) sayesinde 1 m beyaz fren alanındaki gölge/kıvrım gradyanları veya zayıf kenar sensörü hayalet çizgiye dönüşüp freni engellemez.
- **Coreless 1023 Motor-Güvenli Bitiş-Barı Anında Ön-Fren + Zıt-EMK Eşleşmeli Progresif 3S Fren (`iztech v5.3`, `FINISH_ARM_MIN_RUN_MS = 180 ms`):**
  - Yatay bitiş barı (`≥ 300 ms`, `≥ 8` sensör) görüldüğü **ilk milisaniyede** (burun sensör barının `15 mm` önünde olduğu için 8.00 m bitiş fotoselini zaten geçmiş olur!) ileri itkiyi kesip **`0 PWM` elektromanyetik kısa-devre ön-frenine** geçer. 20 mm bitiş barı + `2` beyaz teyit karesi (`~4–5 ms`) boyunca ilk zıt-EMK ve dişli boşluğu `0 A` pil akımıyla alındığı için bar çıkışında ek `PRE_SH` beklemesi sıfırlanır (`0 ms @ 150–210 PWM`, `1–2 ms @ 230–250 PWM`). Barsız pistlerde standart `4–7 ms` `PRE_SH` otomatik korunur.
  1. **Aşama 0 — Arka Geçiş Gecikmesi (`FINISH_CLEAR_AT_HIGH_PWM = 120` → `0 ms`):** Tüm normal 3S hızlarında (`120–250 PWM`) **`0 ms`**.
  2. **Aşama 1 — Bitiş-Barı Anında Ön-Fren (`BRAKE_PRE_SHORT_MS = 4 → 7 ms`, bar üstünde tamamlanır):** Bar üzerinde harcanan süre `PRE_SH`'den düşülür → bar bittiği milisaniyede sıfır bekleme ile ters frene girer!
  3. **Aşama 2 — Zıt-EMK Eşleşmeli Progresif Sabit-Tork Ters Fren (`V_net(t) = E(t) + |V_rev(t)| <= 14.0–14.4 V`):**
     - **Yüksek hızlı girişte (Faz 2A):** Yalnızca güvenli **`-110..-128 PWM`** (`230–250 PWM`'de otomatik **`-117 / -106 PWM`**) uygulayıp fırçaları 3S güvenli zarfı içinde tutar.
     - **Yavaşladıkça yükselen progresif tork (Faz 2B):** Zıt-EMK `0 V`'a indikçe ters komutu **`-128 → -204 PWM`** (`< 10.05 V` depar gerilimi!) olarak yükselterek sabit maksimum fren torkuyla sıfır sürünmeli "zınk" duruş sağlar:
       - `150 PWM`: `remPRE=0ms`, `R=7ms`, `-110 → -144` (`H=86ms`), `T=20ms` (`REV=113ms`, `V_net=11.0 V`)
       - `180 PWM`: `remPRE=0ms`, `R=8ms`, `-128 → -172` (`H=102ms`), `T=21ms` (`REV=131ms`, `V_net=13.0 V`)
       - `210 PWM`: `remPRE=0ms`, `R=10ms`, `-128 → -201` (`H=119ms`), `T=22ms` (`REV=151ms`, `V_net=14.0 V!`)
       - `230–250 PWM`: `remPRE=1–2ms`, `R=11–13ms`, `-117/-106 → -204`, `REV=164–179ms` (`V_net <= 14.4 V!`)
  4. **Aşama 3 — Elektromanyetik Kısa-Devre Freni + Vakum Kilidi (`BRAKE_HOLD_TIME_MS = 400 ms`):** `0 A` pil akımıyla kalan ataleti öldürür; geri kaçma ihtimali sıfırdır.
  5. **Aşama 4 — Kalıcı Kilit + EEPROM Kara Kutu (`disableRobot`, `fwRev = 243` / `iztech v5.3`):** Motorlar ve türbin kapanır (`INH=0`), koşu kaydı EEPROM'a yazılır (`ReadLog.ps1` otomatik çözer). Hakem `STOP` sinyali tüm fazlarda etkindir.

---

## 4. Sahada Hızlı 3S Fren İnce Ayarı (`iztech.ino` — `BATTERY_CELLS == 3` Bloğu)

| Gözlem (gerçek muşamba pistinde) | Ne değiştirilmeli? |
|---|---|
| Hafifçe geri tepiyor | `BRAKE_REVERSE_HOLD_MS` azalt (`90 → 82 ms`) veya `BRAKE_HOLD_SLOPE_PCT` azalt (`50 → 42`) |
| 8 m kaygan muşambada freni biraz daha sıkılaştırmak gerekirse (motor-güvenli sınır içinde) | `BRAKE_HOLD_SLOPE_PCT` artır (`50 → 60`, yüksek hızda düşük-devir fazını uzatır); `BRAKE_REVERSE_START_MAX` (`126`) değerini artırıp yüksek hızda fırça gerilimini `14.3 V` üstüne çıkarmayın |
| 2S yedek pile dönmek gerekirse | `iztech.ino` satır 51: `#define BATTERY_CELLS 2` yapıp tekrar yükleyin |
| Kısa 1–2.5 m okul/koridor testinde | Ek ayar gerekmez (`FINISH_ARM_MIN_RUN_MS = 180UL`, bitiş barı sonrası 2 kare / barsız 10 kare beyaz onayıyla otomatik durur!) |

---

## 5. Doğrulama & USBasp Kara Kutu Okuma

```powershell
powershell -ExecutionPolicy Bypass -File .\Turquoise-Velox\iztech\Validate.ps1
powershell -ExecutionPolicy Bypass -File .\Turquoise-Velox\iztech\ReadLog.ps1
```
