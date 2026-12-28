param(
    [string]$OpenCVBuild = 'E:\opencv510\opencv\build',
    [string]$Iscc = 'ISCC.exe'
)
$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
$vsDir = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (!$vsDir) { throw 'Visual Studio C++ x64 build tools were not found.' }
$msbuild = Join-Path $vsDir 'MSBuild\Current\Bin\amd64\MSBuild.exe'
$redist = Get-ChildItem (Join-Path $vsDir 'VC\Redist\MSVC') -Directory |
    Where-Object { $_.Name -match '^\d+\.\d+\.\d+$' -and (Test-Path (Join-Path $_.FullName 'x64\Microsoft.VC143.CRT\msvcp140.dll')) } |
    Sort-Object { [version]$_.Name } -Descending | Select-Object -First 1
if (!$redist) { throw 'The x64 VC143 CRT redistributable directory was not found.' }
$crtDir = Join-Path $redist.FullName 'x64\Microsoft.VC143.CRT'
$cvDir = (Resolve-Path -LiteralPath $OpenCVBuild).Path
& $msbuild (Join-Path $projectDir 'CameraWorkbench.sln') /p:Configuration=Release /p:Platform=x64 "/p:OpenCVBuild=$cvDir" /nologo /v:minimal
if ($LASTEXITCODE -ne 0) { throw 'Release build failed.' }
& $Iscc "/DOpenCVBuild=$cvDir" "/DCrtDir=$crtDir" (Join-Path $PSScriptRoot 'CameraWorkbench.iss')
if ($LASTEXITCODE -ne 0) { throw 'Installer build failed.' }
