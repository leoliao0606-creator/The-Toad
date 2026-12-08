param(
    [switch]$Flash,
    [string]$PythonExe,
    [ValidateSet('nucleo_h753zi', 'teensy40', 'teensy41')]
    [string]$Board = 'teensy41'
)
$ErrorActionPreference = 'Stop'
$taskRoot = $PSScriptRoot
if (-not $PythonExe) {
    $taskBundledPython = Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
    if (Test-Path -LiteralPath $taskBundledPython) { $PythonExe = $taskBundledPython }
    else { $PythonExe = (Get-Command python -ErrorAction Stop).Source }
}
$taskPackages = Join-Path $taskRoot '.tools\python'
if (-not (Test-Path -LiteralPath (Join-Path $taskPackages 'platformio\__main__.py'))) {
    & $PythonExe -m pip install --target $taskPackages 'platformio==6.1.18' 'pyserial==3.5'
    if ($LASTEXITCODE -ne 0) { throw 'Build-tool installation failed.' }
}
$taskPio = Join-Path $taskRoot 'tools\pio_local.py'
& $PythonExe $taskPio run -e $Board
if ($LASTEXITCODE -ne 0) { throw 'Firmware compilation failed.' }
$taskBuild = Join-Path $taskRoot ".pio\build\$Board"
if ($Board -eq 'nucleo_h753zi') {
    $taskDist = Join-Path $taskRoot 'dist'
    $outputs = 'firmware.bin', 'firmware.elf'
} else {
    $taskDist = Join-Path $taskRoot "dist\$Board"
    $outputs = 'firmware.hex', 'firmware.elf'
}
New-Item -ItemType Directory -Force -Path $taskDist | Out-Null
foreach ($name in $outputs) {
    Copy-Item -LiteralPath (Join-Path $taskBuild $name) -Destination $taskDist -Force
}
if ($Flash) {
    & $PythonExe $taskPio run -e $Board --target upload
    if ($LASTEXITCODE -ne 0) { throw 'Flashing failed. See the programmer error above for the cause.' }
}
