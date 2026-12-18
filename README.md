# Turquoise-Velox — IZTECH RoboLeague Hızlı Çizgi

Team Turquoise'un IZTECH RoboLeague **Hızlı Çizgi** kategorisi (8 m düz çizgi + 1 m fren alanı) için yazdığı yarışma yazılımı ve 3D parçaları.

## İçerik

| Klasör | Açıklama |
|---|---|
| [`Turquoise-Velox/iztech`](Turquoise-Velox/iztech/README.md) | `iztech v5.3` — sabit `215` vakumlu, bitiş barında anında ön-fren + progresif 3S fren (yedek sürüm) |
| [`Turquoise-Velox/iztech-dinamik`](Turquoise-Velox/iztech-dinamik/README.md) | `iztech-dinamik v1.0` — düzlükte dinamik vakum (`215 → 85 → 235 → 215`), otomatik fren telafisi (yarışma sürümü) |
| [`3d_dosyalar`](3d_dosyalar) | Robotun 3D baskı parçaları (STL) ve türbin parçaları için Bambu Studio projeleri (`impeller/*.3mf`) |

## Yükleme

Arduino IDE'de `Turquoise-Velox/iztech-dinamik/iztech-dinamik.ino` (veya `Turquoise-Velox/iztech/iztech.ino`) dosyasını açın; 5 sekme yüklenir. Kart: **Arduino Nano (ATmega328P)**, programlayıcı: **USBasp** → `Sketch > Upload Using Programmer`.

## Doğrulama

Repo kök klasöründen:

```powershell
powershell -ExecutionPolicy Bypass -File .\Turquoise-Velox\iztech-dinamik\Validate.ps1
powershell -ExecutionPolicy Bypass -File .\Turquoise-Velox\iztech\Validate.ps1
```

Native fizik/MEBSTART testleri (`g++`) ve AVR derlemesi (`arduino-cli`) çalışır: `iztech` 115/115, `iztech-dinamik` 128/128 test.
