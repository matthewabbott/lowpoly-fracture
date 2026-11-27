# One-stop build for agents and humans.
#   pwsh tools/build.ps1                      # msvc-release: configure + build
#   pwsh tools/build.ps1 -Preset msvc-debug -Test
#   pwsh tools/build.ps1 -Shaders             # regenerate shader headers first (python tools/shaders.py)
param(
    [string]$Preset = 'msvc-release',
    [switch]$Test,
    [switch]$Shaders,
    [switch]$Fresh
)
$root = Split-Path -Parent $PSScriptRoot
. (Join-Path $PSScriptRoot 'devenv.ps1')
Set-Location $root

if ($Shaders) {
    # tools/shaders.py fetches the pinned sokol-shdc and writes every backend (hlsl5 and glsl430) into one header
    python (Join-Path $PSScriptRoot 'shaders.py')
    if ($LASTEXITCODE -ne 0) { throw 'tools/shaders.py failed' }
}

if ($Fresh -and (Test-Path "build/$Preset")) { Remove-Item -Recurse -Force "build/$Preset" }
if (-not (Test-Path "build/$Preset/CMakeCache.txt")) {
    cmake --preset $Preset
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
cmake --build --preset $Preset
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

if ($Test) {
    ctest --preset $Preset
    exit $LASTEXITCODE
}
