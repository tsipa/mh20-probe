param(
    [string]$ArduinoCli = 'arduino-cli',
    [string]$Port = '',
    # probe_rx: receiver for the original probe (default). station: CC1310 probe station.
    [ValidateSet('probe_rx', 'station')]
    [string]$Sketch = 'probe_rx',
    [switch]$Install
)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path $PSScriptRoot -Parent
$sketchDir = Join-Path (Join-Path $repoRoot 'firmware') $Sketch
# probe_rx keeps its original output folder; other sketches get their own.
if ($Sketch -eq 'probe_rx') { $buildDir = Join-Path $repoRoot 'build\esp32' }
else { $buildDir = Join-Path $repoRoot "build\esp32-$Sketch" }
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
if ($Install) {
    & $ArduinoCli core update-index --additional-urls 'https://espressif.github.io/arduino-esp32/package_esp32_index.json'
    if ($LASTEXITCODE) { throw 'Core index update failed' }
    & $ArduinoCli core install 'esp32:esp32@3.3.12' --additional-urls 'https://espressif.github.io/arduino-esp32/package_esp32_index.json'
    if ($LASTEXITCODE) { throw 'ESP32 core installation failed' }
    & $ArduinoCli lib install --no-deps 'Adafruit GFX Library@1.13.0' 'Adafruit ST7735 and ST7789 Library@1.12.0' 'Adafruit BusIO@1.17.4'
    if ($LASTEXITCODE) { throw 'Library installation failed' }
}
& $ArduinoCli compile --fqbn 'esp32:esp32:esp32' --build-path $buildDir $sketchDir
if ($LASTEXITCODE) { throw 'Build failed' }
if ($Port) {
    & $ArduinoCli upload --fqbn 'esp32:esp32:esp32' --port $Port --input-dir $buildDir $sketchDir
    if ($LASTEXITCODE) { throw 'Upload failed' }
}
Write-Host "Done: $buildDir"
