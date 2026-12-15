$ErrorActionPreference = 'Stop'

$carlaRoot = 'C:\AVT'
$port = 2100
$server = Join-Path $carlaRoot 'CarlaUE4.exe'
$wheel = Join-Path $carlaRoot 'PythonAPI\carla\dist\carla-0.9.16-cp312-cp312-win_amd64.whl'
$manualControl = Join-Path $carlaRoot 'PythonAPI\examples\manual_control.py'
$driver = Join-Path $PSScriptRoot 'drive_rajagiri.py'
$venv = Join-Path (Split-Path -Parent $PSScriptRoot) '.venv'
$python = Join-Path $venv 'Scripts\python.exe'

foreach ($file in @($server, $wheel, $manualControl, $driver)) {
    if (-not (Test-Path -LiteralPath $file -PathType Leaf)) {
        throw "Required file missing: $file"
    }
}

if (-not (Test-Path -LiteralPath $python -PathType Leaf)) {
    $launcher = Get-Command py.exe -CommandType Application -ErrorAction SilentlyContinue
    if (-not $launcher) {
        throw 'The Python launcher (py.exe) is required to create .venv. Install 64-bit Python 3.12 with the Python launcher.'
    }

    Write-Host 'Creating the Python 3.12 environment...'
    & $launcher.Source -3.12 -m venv $venv
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $python -PathType Leaf)) {
        throw 'Could not create .venv with Python 3.12.'
    }
}

& $python -c "import struct, sys; sys.exit(0 if sys.version_info[:2] == (3, 12) and struct.calcsize('P') == 8 else 1)"
if ($LASTEXITCODE -ne 0) {
    throw 'The existing .venv requires a working 64-bit Python 3.12 installation.'
}

& $python -c "from importlib.util import find_spec; import sys; sys.exit(0 if all(find_spec(name) for name in ('carla', 'pygame', 'numpy')) else 1)"
if ($LASTEXITCODE -ne 0) {
    Write-Host 'Installing the CARLA driving dependencies...'
    & $python -m pip install $wheel pygame 'numpy<2'
    if ($LASTEXITCODE -ne 0) {
        throw 'Dependency installation failed. Rerun this script after resolving the pip error above.'
    }
}

if (-not (Get-NetTCPConnection -State Listen -LocalPort $port -ErrorAction SilentlyContinue)) {
    Write-Host "Starting CARLA on port $port..."
    Start-Process -FilePath $server -WorkingDirectory $carlaRoot `
        -ArgumentList "-carla-rpc-port=$port", '-RenderOffScreen', '-nosound' `
        -WindowStyle Hidden
}

Push-Location -LiteralPath $PSScriptRoot
try {
    & $python $driver --carla-root $carlaRoot --port $port --startup-timeout 180
    if ($LASTEXITCODE -ne 0) {
        throw "The Rajagiri driving client exited with code $LASTEXITCODE."
    }
}
finally {
    Pop-Location
}

