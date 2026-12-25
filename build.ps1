$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$outDir = Join-Path $root 'dist/windows'
$zip = Join-Path $root 'dist/CatCursor-Windows-x64.zip'

cargo build --release --bin CatCursor
if ($LASTEXITCODE -ne 0) { throw 'cargo build --release failed' }

New-Item -ItemType Directory -Force -Path $outDir | Out-Null
Copy-Item -LiteralPath (Join-Path $root 'target/release/CatCursor.exe') -Destination (Join-Path $outDir 'CatCursor.exe') -Force
Compress-Archive -LiteralPath (Join-Path $outDir 'CatCursor.exe'), (Join-Path $root 'LICENSE'), (Join-Path $root 'README.md') -DestinationPath $zip -Force
Get-FileHash -LiteralPath $zip -Algorithm SHA256
