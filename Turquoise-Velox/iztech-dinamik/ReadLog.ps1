param(
  [string]$DecodeOnly = "",
  [string]$OutFile = "",
  [string]$Programmer = "usbasp",
  [string]$Mcu = "m328p"
)

$ErrorActionPreference = "Stop"

function Find-Avrdude {
  $root = Join-Path $env:LOCALAPPDATA "Arduino15\packages\arduino\tools\avrdude"
  if (Test-Path $root) {
    $exe = Get-ChildItem -Path $root -Recurse -Filter "avrdude.exe" -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($exe) {
      $conf = Join-Path (Split-Path (Split-Path $exe.FullName -Parent) -Parent) "etc\avrdude.conf"
      $confPath = ""
      if (Test-Path $conf) { $confPath = $conf }
      return @{ Exe = $exe.FullName; Conf = $confPath }
    }
  }
  $cmd = Get-Command avrdude -ErrorAction SilentlyContinue
  if ($cmd) { return @{ Exe = $cmd.Source; Conf = "" } }
  return $null
}

$binPath = $DecodeOnly
if (-not $binPath) {
  $tool = Find-Avrdude
  if (-not $tool) {
    throw "avrdude.exe bulunamadi (Arduino IDE AVR paketi kurulu degil)."
  }
  if (-not $OutFile) {
    $stamp = Get-Date -Format "yyyyMMdd_HHmmss"
    $OutFile = Join-Path $PSScriptRoot "iztech_dinamik_log_$stamp.bin"
  }
  $args = @()
  if ($tool.Conf) { $args += @("-C", $tool.Conf) }
  $args += @("-c", $Programmer, "-p", $Mcu, "-U", "eeprom:r:${OutFile}:r")
  Write-Host "=== USBasp ile IZTECH EEPROM okunuyor -> $OutFile ===" -ForegroundColor Cyan
  & $tool.Exe @args
  if ($LASTEXITCODE -ne 0) {
    throw "avrdude EEPROM okuma basarisiz (cikis kodu $LASTEXITCODE)."
  }
  $binPath = $OutFile
}

if (-not (Test-Path $binPath)) {
  throw "Dosya bulunamadi: $binPath"
}

[byte[]]$buf = [System.IO.File]::ReadAllBytes($binPath)
if ($buf.Length -lt 12) {
  throw "Gecersiz EEPROM dosyasi (boyut $($buf.Length) byte)."
}

$magic = [System.Text.Encoding]::ASCII.GetString($buf, 0, 4)
if ($magic -ne "ATLS") {
  throw "ATLS basligi bulunamadi (okunan: '$magic'). Robot henuz bir kosu tamamlayip kilitlenmemis olabilir."
}

$ver = $buf[4]
$mode = $buf[5]
$count = $buf[6]
$recLen = $buf[7]
$flags = $buf[8]
$periodMs = [int]$buf[9] + ([int]$buf[10] -shl 8)
$stopCode = $buf[11]

$stopNames = @{
  0 = "Normal / Bilinmiyor"
  1 = "Kumanda STOP (MEBSTART HIGH)"
  2 = "Acil Manuel Durdurma (SW1+SW2)"
  3 = "ADC Donanim Hatasi"
  4 = "Kontrol Dongusu Kilitlenmesi (>20ms)"
  5 = "Otonom Bitis Freni (Beyaz Alan Tamamlandi)"
  6 = "Baslangic Cizgi Yok Failsafe (500ms)"
  7 = "Koyu Zemin / Yatay Bar Failsafe (200ms)"
  8 = "7 sn Termal / Kacis Guvenlik Limiti"
  9 = "Fren Sirasinda Kumanda STOP"
}
$phaseNames = @("SPRINT", "CLEAR ", "PRE_SH", "REV_BK", "HOLD  ", "RSTOP ", "LOCK  ", "P7    ")
$subNames   = @("WHITE ", "LINE  ", "WIDE  ", "SPECK ", "BRAKE ", "LOWVAC", "S6    ", "S7    ")
$flagNames  = @("-- ", "WB ", "AR ", "WA ")

$velPwm = 0
Write-Host ""
Write-Host "=== TURQUOISE-VELOX IZTECH KARA KUTU RAPORU ===" -ForegroundColor Green
Write-Host ("Dosya        : {0} ({1} byte)" -f $binPath, $buf.Length)
Write-Host ("Baslik       : ATLS v{0} | Mod={1} | Kayit={2} x {3}B | Heartbeat={4}ms" -f $ver, $mode, $count, $recLen, $periodMs)
Write-Host ("Cizgi Modu   : {0}" -f ($(if (($flags -band 1) -eq 1) { "SW2 (Siyah cizgi / Beyaz zemin)" } else { "SW1 (Beyaz cizgi / Siyah zemin)" })))
Write-Host ("Durus Sebebi : [{0}] {1}" -f $stopCode, $(if ($stopNames.ContainsKey([int]$stopCode)) { $stopNames[[int]$stopCode] } else { "Kod $stopCode" }))

if ($buf.Length -ge 984 -and [System.Text.Encoding]::ASCII.GetString($buf, 960, 4) -eq "VLX1") {
  $velPwm = [int]$buf[964]
  $kp = $buf[965] / 100.0
  $kd = $buf[966] / 100.0
  $wrapped = ($buf[967] -ne 0)
  $fwRevStr = "iztech"
  if ($buf.Length -ge 986 -and $buf[984] -eq 0xA5) {
    $rev = [int]$buf[985]
    if ($rev -ge 250) {
      $fwRevStr = ("iztech-dinamik v1.{0}" -f ($rev - 250))
    } elseif ($rev -ge 240) {
      if ($rev -eq 240) { $fwRevStr = "iztech v5" }
      else { $fwRevStr = ("iztech v5.{0}" -f ($rev - 240)) }
    } elseif ($rev -ge 230) {
      if ($rev -eq 230) { $fwRevStr = "iztech v4" }
      else { $fwRevStr = ("iztech v4.{0}" -f ($rev - 230)) }
    } elseif ($rev -ge 220) {
      if ($rev -eq 220) { $fwRevStr = "iztech v3" }
      else { $fwRevStr = ("iztech v3.{0}" -f ($rev - 220)) }
    } elseif ($rev -ge 210) {
      $fwRevStr = ("iztech v2.{0}" -f ($rev - 210))
    } else {
      $fwRevStr = ("rev {0}" -f $rev)
    }
  }
  Write-Host ("Firmware Rev : {0}" -f $fwRevStr)
  Write-Host ("Ayarlar      : velocityPWM={0} | KP={1:N2} | KD={2:N2} | Halka Tasmasi={3}" -f $velPwm, $kp, $kd, $(if ($wrapped) { "EVET (son $count olay)" } else { "HAYIR (tam kosu)" }))
  $cStr = @()
  $minC = 255
  for ($i = 0; $i -lt 16; $i++) {
    $c = [int]$buf[968 + $i]
    if ($c -lt $minC) { $minC = $c }
    $cStr += ("S{0}:{1}" -f $i, $c)
  }
  Write-Host ("Kalibrasyon  : minKontrast={0} | {1}" -f $minC, ($cStr -join " "))
  if ($buf.Length -ge 1002 -and $buf[986] -eq 0x5A) {
    $a6Idle = $buf[987]; $a6Pre = $buf[988]; $a6R25 = $buf[989]; $a6Rpk = $buf[990]; $a6Hld = $buf[991]
    $a7Idle = $buf[992]; $a7Pre = $buf[993]; $a7R25 = $buf[994]; $a7Rpk = $buf[995]; $a7Hld = $buf[996]
    $a6Min = $buf[997]; $a6Max = $buf[998]; $a7Min = $buf[999]; $a7Max = $buf[1000]
    $preSet = $buf[1001]
    Write-Host ("Guc/Surucu   : ADC6 [IDLE={0} PRE={1} R25={2} RPK={3} HLD={4} | min={5} max={6}]  ADC7 [IDLE={7} PRE={8} R25={9} RPK={10} HLD={11} | min={12} max={13}]  preSet={14}ms" -f $a6Idle,$a6Pre,$a6R25,$a6Rpk,$a6Hld,$a6Min,$a6Max,$a7Idle,$a7Pre,$a7R25,$a7Rpk,$a7Hld,$a7Min,$a7Max,$preSet)
  }
}

if ($mode -ne 5 -or $recLen -ne 6) {
  Write-Warning "Bu dosya Velox Mode 5 (6-byte) formatinda degil; ham baslik gosterildi."
  exit 0
}

Write-Host ""
Write-Host "  #   t_ms  dt  [S0............S15] PHASE   SUB     FL  L_PWM  R_PWM"
Write-Host "---------------------------------------------------------------------"
$tMs = 0
$sprintMs = 0
$brakeStartMs = -1
$brakeEndMs = -1
$minRevPwm = 0
$recs = New-Object System.Collections.ArrayList
for ($i = 0; $i -lt $count; $i++) {
  $off = 12 + $i * 6
  if ($off + 6 -gt $buf.Length) { break }
  $dt = [int]$buf[$off]
  $tMs += $dt
  $mask = [int]$buf[$off + 1] + ([int]$buf[$off + 2] -shl 8)
  $st = [int]$buf[$off + 3]
  $pIdx = $st -band 7
  $sIdx = ($st -shr 3) -band 7
  $fIdx = ($st -shr 6) -band 3
  $rawL = [int]$buf[$off + 4]; if ($rawL -ge 128) { $rawL -= 256 }
  $rawR = [int]$buf[$off + 5]; if ($rawR -ge 128) { $rawR -= 256 }
  $pwmL = $rawL * 2
  $pwmR = $rawR * 2
  $chars = New-Object char[] 16
  for ($b = 0; $b -lt 16; $b++) {
    $chars[$b] = if (($mask -band (1 -shl $b)) -ne 0) { '#' } else { '.' }
  }
  $maskStr = -join $chars
  Write-Host ("{0,3} {1,6} {2,3}  [{3}] {4}  {5}  {6} {7,5}  {8,5}" -f $i, $tMs, $dt, $maskStr, $phaseNames[$pIdx], $subNames[$sIdx], $flagNames[$fIdx], $pwmL, $pwmR)
  [void]$recs.Add(@{ t=$tMs; dt=$dt; mask=$mask; ph=$pIdx; sub=$sIdx; l=$pwmL; r=$pwmR; fwd=($pwmL + $pwmR) / 2.0; steer=[Math]::Abs($pwmL - $pwmR) / 2.0 })

  if ($pIdx -eq 0) { $sprintMs = $tMs }
  if ($pIdx -ge 1 -and $pIdx -le 4) {
    if ($brakeStartMs -lt 0) { $brakeStartMs = $tMs }
    $brakeEndMs = $tMs
  }
  if ($pwmL -lt $minRevPwm) { $minRevPwm = $pwmL }
  if ($pwmR -lt $minRevPwm) { $minRevPwm = $pwmR }
}

$totSprintMs = 0; $totFwdMs = 0.0
$cruiseMs = 0; $cruiseFwdMs = 0.0; $cruiseMaxSteer = 0; $cruiseNegMs = 0; $cruiseCenterMs = 0; $cruiseLowVacMs = 0
$clearMs = 0; $barPreMs = 0; $preShMs = 0; $revMs = 0; $holdMs = 0
$rampDoneMs = 0
for ($i = 0; $i -lt $recs.Count; $i++) {
  if ($recs[$i].ph -eq 0 -and $velPwm -gt 0 -and $recs[$i].fwd -ge ($velPwm - 4)) {
    $rampDoneMs = $recs[$i].t
    break
  }
}
for ($i = 1; $i -lt $recs.Count; $i++) {
  $p = $recs[$i - 1]
  $c = $recs[$i]
  $d = [int]$c.dt
  if ($p.ph -eq 0) {
    $isFinishBarPreShort = ($rampDoneMs -gt 0 -and $p.t -ge $rampDoneMs -and $p.l -eq 0 -and $p.r -eq 0 -and ($p.sub -eq 2 -or $p.sub -eq 0))
    if ($isFinishBarPreShort) {
      $barPreMs += $d
    } else {
      $totSprintMs += $d
      $totFwdMs += $p.fwd * $d
      if ($rampDoneMs -gt 0 -and $p.t -ge $rampDoneMs) {
        $cruiseMs += $d
        $cruiseFwdMs += $p.fwd * $d
        if ($p.steer -gt $cruiseMaxSteer) { $cruiseMaxSteer = $p.steer }
        if ($p.l -lt 0 -or $p.r -lt 0) { $cruiseNegMs += $d }
        if (($p.mask -band (-bnot 0x03C0)) -eq 0 -and $p.mask -ne 0) { $cruiseCenterMs += $d }
        if ($p.sub -eq 5) { $cruiseLowVacMs += $d }
      }
    }
  } elseif ($p.ph -eq 1) { $clearMs += $d }
  elseif ($p.ph -eq 2) { $preShMs += $d }
  elseif ($p.ph -eq 3) { $revMs += $d }
  elseif ($p.ph -eq 4) { $holdMs += $d }
}

Write-Host ""
Write-Host "=== IZTECH DEPAR & FREN OZETI ===" -ForegroundColor Yellow
Write-Host ("Depar Suresi : {0} ms" -f $sprintMs)
if ($totSprintMs -gt 0 -and $velPwm -gt 0) {
  $avgAll = $totFwdMs / $totSprintMs
  Write-Host ("Genel Verim  : {0:N1} / {1} PWM ({2:N1}%)  [Rampa dahil]" -f $avgAll, $velPwm, (100.0 * $avgAll / $velPwm))
}
if ($cruiseMs -gt 0 -and $velPwm -gt 0) {
  $avgCr = $cruiseFwdMs / $cruiseMs
  $lvInfo = if ($cruiseLowVacMs -gt 0) { " | DusukVakum={0}ms ({1:N1}%)" -f $cruiseLowVacMs, (100.0 * $cruiseLowVacMs / $cruiseMs) } else { "" }
  Write-Host ("Seyir Verimi : {0:N1} / {1} PWM ({2:N1}%)  [{3} ms | MaksDireksiyon={4} | TersDarbe={5} ms | MerkezS6..S9={6:N1}%{7}]" -f $avgCr, $velPwm, (100.0 * $avgCr / $velPwm), $cruiseMs, $cruiseMaxSteer, $cruiseNegMs, (100.0 * $cruiseCenterMs / $cruiseMs), $lvInfo)
}
if ($brakeStartMs -ge 0) {
  $totPreMs = $barPreMs + $preShMs
  $totBrkMs = $clearMs + $totPreMs + $revMs + $holdMs
  $preDetail = if ($barPreMs -gt 0) { "{0}ms ({1}ms bar+{2}ms)" -f $totPreMs, $barPreMs, $preShMs } else { "{0}ms" -f $preShMs }
  Write-Host ("Fren Fazlari : CLEAR={0}ms | PRE_SH={1} | REV_BK={2}ms (tepe {3} PWM) | HOLD={4}ms  [Toplam {5} ms]" -f $clearMs, $preDetail, $revMs, $minRevPwm, $holdMs, $totBrkMs)
} else {
  Write-Host "Fren Fazina Girilmedi!" -ForegroundColor Red
}
