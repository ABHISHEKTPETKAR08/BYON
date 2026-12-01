<#
  flash.ps1 - detect ESP board, compile, erase+flash, and capture boot logs.

  Usage (from the BYON folder):
    powershell -ExecutionPolicy Bypass -File .\ESP_AP_WebServer\tools\flash.ps1
    powershell -ExecutionPolicy Bypass -File .\ESP_AP_WebServer\tools\flash.ps1 -Manual
    powershell -ExecutionPolicy Bypass -File .\ESP_AP_WebServer\tools\flash.ps1 -Port COM5 -Baud 115200 -NoErase

  -Manual : you hold the FLASH/BOOT button and tap RST/EN yourself; esptool will
            not toggle DTR/RTS before connecting (--before no-reset).
  -WaitSeconds : how long to wait for the USB-serial port to appear (default 120).
#>
param(
  [string]$Port = "",
  [int]$Baud = 115200,
  [switch]$Manual,
  [switch]$NoErase,
  [int]$WaitSeconds = 120,
  [int]$MonitorSeconds = 15,
  [string]$Sketch = (Split-Path $PSScriptRoot -Parent)   # e.g. -Sketch .\ESP32_IoT_Hub
)
$ErrorActionPreference = "Stop"
$Cli    = "C:\Program Files\Arduino CLI\arduino-cli.exe"
$Cfg    = "$env:USERPROFILE\.arduino15\arduino-cli.yaml"
$Sketch = (Resolve-Path $Sketch).Path
$Name   = Split-Path $Sketch -Leaf
$Build  = Join-Path $env:TEMP "esp_build_$Name"
$Before = if ($Manual) { "no-reset" } else { "default-reset" }

function Step($t) { Write-Host "`n=== $t ===" -ForegroundColor Cyan }

# Run esptool, retrying (manual mode: gives you time to re-enter download mode).
function Esptool([string[]]$EspArgs, [int]$Tries = 3) {
  $ErrorActionPreference = "Continue"   # PS 5.1: native stderr + 2>&1 must not throw
  for ($i = 1; $i -le $Tries; $i++) {
    $out = (python -m esptool --port $Port --baud $Baud @EspArgs 2>&1 | Out-String)
    Write-Host $out
    if ($LASTEXITCODE -eq 0) { return $out }
    if ($i -lt $Tries) {
      if ($Manual) { Write-Host ">>> Hold FLASH/BOOT, tap RST/EN, keep holding FLASH. Retrying in 5 s ($i/$Tries)" -ForegroundColor Yellow }
      Start-Sleep -Seconds 5
    }
  }
  throw "esptool $($EspArgs -join ' ') failed after $Tries attempts"
}

# ---- 1. Find the USB-UART bridge (CH340/CH9102 / CP210x / FTDI) ----
Step "1. Scanning serial ports"
$finder = @"
import serial.tools.list_ports as l
ids = ('1A86:7523','1A86:55D4','10C4:EA60','0403:6001','0403:6015')
for p in l.comports():
    if any(i in p.hwid.upper() for i in ids):
        print(p.device + '|' + p.description); break
"@
if (-not $Port) {
  $deadline = (Get-Date).AddSeconds($WaitSeconds)
  while (-not $Port -and (Get-Date) -lt $deadline) {
    $hit = (python -c $finder | Out-String).Trim()
    if ($hit) { $Port, $desc = $hit -split '\|', 2; Write-Host "Found $Port ($desc)" }
    else { Write-Host "Waiting for an ESP USB-serial device..."; Start-Sleep -Seconds 3 }
  }
}
if (-not $Port) { throw "No CH340/CP210x/FTDI port appeared in $WaitSeconds s. Use a DATA USB cable and check Device Manager > Ports." }

# ---- 2. Port sanity check (catches 'busy' and CH340 error 31) ----
Step "2. Checking $Port can be opened and configured"
python -c "import serial,sys; s=serial.Serial(sys.argv[1],int(sys.argv[2])); s.close(); print('port OK')" $Port $Baud
if ($LASTEXITCODE -ne 0) { throw "Port $Port is busy or failing. Close any Serial Monitor; if error 31, replug or use another cable/port." }

# ---- 3. Identify the chip (ROM loader only, stays in download mode) ----
Step "3. Identifying chip"
if ($Manual) { Write-Host ">>> Hold FLASH/BOOT, tap RST/EN, keep holding FLASH now." -ForegroundColor Yellow; Start-Sleep -Seconds 4 }
$id = Esptool @("--before", $Before, "--after", "no-reset", "--no-stub", "chip-id")
if     ($id -match 'ESP32-S3') { $chip='ESP32-S3'; $fqbn='esp32:esp32:esp32s3'; $mon=115200 }
elseif ($id -match 'ESP32-C3') { $chip='ESP32-C3'; $fqbn='esp32:esp32:esp32c3'; $mon=115200 }
elseif ($id -match 'ESP32-S2') { $chip='ESP32-S2'; $fqbn='esp32:esp32:esp32s2'; $mon=115200 }
elseif ($id -match 'ESP32')    { $chip='ESP32';    $fqbn='esp32:esp32:esp32';   $mon=115200 }
elseif ($id -match 'ESP8266')  { $chip='ESP8266';  $fqbn='esp8266:esp8266:nodemcuv2'; $mon=74880 }
else   { throw "Could not identify the chip (see esptool output above)." }
Write-Host "Detected $chip -> $fqbn (monitor $mon baud)" -ForegroundColor Green

# ---- 4. Compile (no port needed) ----
Step "4. Compiling for $chip"
& $Cli compile --config-file $Cfg --fqbn $fqbn --build-path $Build $Sketch
if ($LASTEXITCODE -ne 0) { throw "compile failed" }
$bin = if ($chip -eq 'ESP8266') { "$Build\$Name.ino.bin" } else { "$Build\$Name.ino.merged.bin" }
if (-not (Test-Path $bin)) { throw "Firmware image not found: $bin" }

# ---- 5. Erase (wipes stale SDK Wi-Fi config) + write in one session ----
Step "5. Flashing $([IO.Path]::GetFileName($bin)) at 0x0"
$wf = @("--before", $Before, "--after", "hard-reset", "write-flash")
if (-not $NoErase) { $wf += "--erase-all" }
$wf += @("0x0", $bin)
if ($Manual) { Write-Host ">>> Keep holding FLASH (tap RST/EN again if the chip was reset)." -ForegroundColor Yellow; Start-Sleep -Seconds 3 }
Esptool $wf | Out-Null
if ($Manual) { Write-Host ">>> Release FLASH now. The board will reboot into the new firmware." -ForegroundColor Yellow; Start-Sleep -Seconds 3 }

# ---- 6. Boot log ----
Step "6. Boot verification log ($mon baud)"
python "$PSScriptRoot\serial_monitor.py" $Port $mon $MonitorSeconds
