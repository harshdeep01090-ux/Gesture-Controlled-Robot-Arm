# Installs finger tracking into this folder (134 MB download). Run once:
#   powershell -ExecutionPolicy Bypass -File setup.ps1
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$python = "$here\.venv\Scripts\python.exe"
$model = "$here\hand_landmarker.task"

if (-not (Test-Path $python)) {
    python -m venv "$here\.venv"
    if ($LASTEXITCODE) { throw 'Could not create the Python environment. Is Python 3.11 installed?' }
}
& $python -m pip install --disable-pip-version-check --only-binary :all: -r "$here\requirements.txt"
if ($LASTEXITCODE) { throw 'Installing the packages failed.' }

if (-not (Test-Path $model)) {
    $ProgressPreference = 'SilentlyContinue'
    $url = 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task'
    Invoke-WebRequest -UseBasicParsing $url -OutFile "$model.part"
    Move-Item "$model.part" $model
}
Write-Host 'Ready.'
