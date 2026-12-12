# Builds vibe-fmm-o.wasm + .zip like the SDK's tools/build.sh (Windows port).
# Needs Zig 0.13.0 (env ZIG, zig on PATH, or the copy in %TEMP%\opencode\zig013)
# and the Vibe FM SDK (env VIBE_SDK, ..\vibe-fm-sdk, or the Temp clone).
param([switch]$Check)
$ErrorActionPreference = 'Continue'
$root = $PSScriptRoot
$zig = $env:ZIG
if (-not $zig) { $z = Get-ChildItem "$env:TEMP\opencode\zig013" -Recurse -Filter zig.exe -ErrorAction SilentlyContinue | Select-Object -First 1; if ($z) { $zig = $z.FullName } }
if (-not $zig) { $zig = 'zig' }
$sdk = $env:VIBE_SDK
if (-not $sdk -and (Test-Path "$root\..\vibe-fm-sdk\sdk\include\vibe.h")) { $sdk = Resolve-Path "$root\..\vibe-fm-sdk" }
if (-not $sdk) { $sdk = "$env:TEMP\opencode\vibe-fm-sdk" }
if (-not (Test-Path "$sdk\sdk\include\vibe.h")) { throw "Vibe SDK not found (set VIBE_SDK): $sdk" }
$id = Split-Path $root -Leaf
$obj = "$root\build\obj"; $out = "$root\build"
New-Item -ItemType Directory -Force $obj, $out | Out-Null
$sources = @(Get-ChildItem $root -Filter *.c | ForEach-Object FullName) + @("$root\engine\drone.c", "$sdk\sdk\src\vibe_sdk.c", "$sdk\sdk\src\vibe_font.c")
$objs = @()
foreach ($f in $sources) {
  $o = "$obj\$([IO.Path]::GetFileNameWithoutExtension($f)).o"; $objs += $o
  & $zig cc -target wasm32-freestanding -O2 -ffast-math -fno-builtin-memset -matomics -mbulk-memory `
    -I"$sdk\sdk\include" -I"$sdk\sdk\src" -I"$root\engine" -I$root -Wall -Wno-unused-function -c -o $o $f
  if ($LASTEXITCODE -ne 0) { throw "compile failed: $f" }
}
& $zig wasm-ld --no-entry --export-dynamic --export=__heap_base --export=__data_end `
  --shared-memory --max-memory=67108864 -z stack-size=262144 -o "$out\$id.wasm" $objs
if ($LASTEXITCODE -ne 0) { throw 'link failed' }
Copy-Item "$root\firmware.json" "$out\$id.json" -Force
if (Test-Path "$root\icon.png") { Copy-Item "$root\icon.png" "$out\$id.png" -Force }
if (Test-Path "$root\cheatsheet.html") { Copy-Item "$root\cheatsheet.html" "$out\$id.cheat.html" -Force }
if (Test-Path "$root\docs\firmware") {   # keep the hosted GitHub Pages emulator current
  Copy-Item "$out\$id.wasm" "$root\docs\firmware\$id.wasm" -Force
  if (Test-Path "$out\$id.cheat.html") { Copy-Item "$out\$id.cheat.html" "$root\docs\firmware\$id.cheat.html" -Force }
}
$zip = "$out\$id.zip"; if (Test-Path $zip) { Remove-Item $zip }
& py -3.12 -c "import zipfile,sys,os; z=zipfile.ZipFile(sys.argv[1],'w',zipfile.ZIP_DEFLATED); [z.write(p,os.path.basename(p)) for p in sys.argv[2:]]; z.close()" $zip "$out\$id.wasm" "$out\$id.json" $(if (Test-Path "$out\$id.png") { "$out\$id.png" })
Write-Host "built build\$id.wasm ($([math]::Round((Get-Item "$out\$id.wasm").Length/1KB)) KB) + build\$id.zip"
if ($Check) { & node "$sdk\tools\vibe-check.mjs" "$out\$id.wasm"; exit $LASTEXITCODE }
