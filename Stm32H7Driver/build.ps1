param(
    [switch]$Flash,
    [string]$PythonExe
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
& $PythonExe $taskPio run
if ($LASTEXITCODE -ne 0) { throw 'Firmware compilation failed.' }
$taskDist = Join-Path $taskRoot 'dist'
New-Item -ItemType Directory -Force -Path $taskDist | Out-Null
Copy-Item -LiteralPath (Join-Path $taskRoot '.pio\build\nucleo_h753zi\firmware.bin') -Destination $taskDist -Force
Copy-Item -LiteralPath (Join-Path $taskRoot '.pio\build\nucleo_h753zi\firmware.elf') -Destination $taskDist -Force
if ($Flash) {
    & $PythonExe $taskPio run --target upload
    if ($LASTEXITCODE -ne 0) { throw 'Flashing failed. See the programmer error above for the cause.' }
}

