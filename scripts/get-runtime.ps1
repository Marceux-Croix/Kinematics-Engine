# Puts the library that runs the neural tracker in models\locotrack (Windows).
# It is ONNX Runtime from Microsoft, MIT License. Needed once; after that no network.
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$version = '1.23.2'
$sum = '0b38df9af21834e41e73d602d90db5cb06dbd1ca618948b8f1d66d607ac9f3cd'
$folder = Join-Path (Split-Path $PSScriptRoot) 'models\locotrack'
$work = Join-Path ([IO.Path]::GetTempPath()) ([Guid]::NewGuid())
New-Item -ItemType Directory $work | Out-Null
try {
    $file = Join-Path $work 'runtime.zip'
    Invoke-WebRequest -UseBasicParsing -OutFile $file "https://github.com/microsoft/onnxruntime/releases/download/v$version/onnxruntime-win-x64-$version.zip"
    if ((Get-FileHash $file -Algorithm SHA256).Hash -ne $sum) { throw 'The file is not the expected one. Nothing was installed.' }
    Expand-Archive $file $work
    Copy-Item (Join-Path $work "onnxruntime-win-x64-$version\lib\onnxruntime.dll") $folder
    "Ready: $folder"
    # The library needs the C++ runtime of Windows, version 14.40 or later. Most computers
    # have it already.
    $cpp = Join-Path $env:SystemRoot 'System32\msvcp140.dll'
    if (-not (Test-Path $cpp) -or (Get-Item $cpp).VersionInfo.FileVersionRaw -lt [Version]'14.40') {
        Write-Warning 'The Microsoft Visual C++ Redistributable (x64) is missing or too old. Install the latest one from Microsoft, or the program uses its simple tracker, which finds fewer points.'
    }
} finally { Remove-Item -Recurse -Force $work }
