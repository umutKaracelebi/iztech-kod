# Turquoise-Velox IZTECH-DINAMIK v1.0 — Dinamik Vakumlu 8m Depar + Akıllı 1m Fren

Kanıtlanmış **`iztech v5.3`** tabanı üzerine geliştirilen **dinamik vakum kontrollü** deneysel yarışma sürümüdür. (`Turquoise-Velox/iztech` sabit `215` vakumlu yedek olarak korunur.)

---

## 1. Dinamik Vakum Nasıl Çalışır?

| Faz | Türbin PWM | Fiziksel Amaç |
|---|---|---|
| **Kalkış & Başlangıç Barı** (`0..180 ms` + merkez oturuşu) | `65 → 215` (85 ms rampa) → **`215`** | Patinajsız 3S kalkış ve Başlangıç Barı çıkışında tam tutunma |
| **Düzlük Seyri (`LOWVAC`)** (`\|err\| ≤ 1000` ≥ 19 ms) | `215 → 85` (`55 ms` yumuşak iniş) → **`85`** | Emiş kuvveti $F \propto \text{devir}^2$ olduğu için **`(85/215)^2 = %15.6` → ~%84 daha az etek/yuvarlanma sürtünmesi** ve 2S pil ucu tasarrufu; rotor `65 PWM` stiction üstünde dönmeye devam eder |
| **Düzlükte Sapma / Sarsıntı** (`\|err\| > 1600` veya uç kaybı) | **Anında `215`** | Muşamba dalgasında savrulma/spin sıfırlanır; merkeze dönünce tekrar `85`'e iner |
| **Bitiş Barı & Fren Başlangıcı** (ilk milisaniyede!) | **`235` (`45 ms` devirlenme darbesi) → `215`** | `2S` ucunda `~7.37 V ≤ 7.4 V` anma sınırında fanı hızla devirlendirir; ardından `REV_BK + HOLD` boyunca `215` sabitlenir |
| **Otomatik Fren Telafisi** | Vakum açığına orantılı | `85 PWM`'den frene girilirse ilk `30 ms` lastik kilitlemesin diye `pStart -10` yumuşatılır, tam vakum oturunca plato **`+12..24 ms`** uzatılır (`215`'ten girildiyse telafi otomatik `0`) |

---

## 2. Dosya Yapısı (Arduino IDE — 5 Sekme)

`Turquoise-Velox/iztech-dinamik/iztech-dinamik.ino` açıldığında 5 sekme yüklenir:
`iztech-dinamik` | `Motors` | `RunControl` | `Sensors` | `UI`

---

## 3. Sahada Hızlı İnce Ayar (`iztech-dinamik.ino`)

| Gözlem | Ne değiştirilmeli? |
|---|---|
| Düzde daha da düşük sürtünme denemek | `IMPELLER_CRUISE_PWM` düşür (`85 → 70`; `65` altına inmeyin, fan durur ve frende yetişemez) |
| Fren mesafesi fazla uzadı / ilk anda kaydı | `IMPELLER_CRUISE_PWM` artır (`85 → 110`) veya `BRAKE_DYN_VAC_HOLD_BASE_MS` artır (`12 → 18 ms`) |
| Hafif geri tepme oldu | `BRAKE_DYN_VAC_HOLD_BASE_MS` azalt (`12 → 6 ms`) |
| 2S devirlenme darbesini tam `215` tavanında tutmak | `IMPELLER_BRAKE_KICK_PWM` değerini `235 → 215` yapın |

---

## 4. Doğrulama & Kara Kutu Okuma

```powershell
powershell -ExecutionPolicy Bypass -File .\Turquoise-Velox\iztech-dinamik\Validate.ps1
powershell -ExecutionPolicy Bypass -File .\Turquoise-Velox\iztech-dinamik\ReadLog.ps1
```

`ReadLog.ps1` raporunda vakumun düştüğü satırlar **`LOWVAC`** etiketiyle, düşük vakumda geçen süre ise **`Seyir Verimi`** satırında **`DusukVakum=...ms (%...)`** olarak görünür (`fwRev = 250` → `iztech-dinamik v1.0`).
