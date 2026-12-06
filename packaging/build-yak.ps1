# Builds the Rhino Package Manager (Yak) package into artifacts\.
# Usage: powershell -File packaging\build-yak.ps1
# Publishing is a separate, manual step: "C:\Program Files\Rhino 8\System\Yak.exe" push artifacts\<file>.yak
param([string]$Configuration = "Release")
$ErrorActionPreference = "Stop"

$root = Split-Path $PSScriptRoot -Parent
[xml]$props = Get-Content (Join-Path $root "Directory.Build.props")
$version = @($props.Project.PropertyGroup.Version | Where-Object { $_ })[0]

dotnet build (Join-Path $root "src\Sawyer.Grasshopper\Sawyer.Grasshopper.csproj") -c $Configuration
if ($LASTEXITCODE -ne 0) { throw "Build failed." }

$out = Join-Path $root "src\Sawyer.Grasshopper\bin\$Configuration\net8.0"
$artifacts = Join-Path $root "artifacts"
$stage = Join-Path $artifacts "yak"
if (Test-Path $stage) { Remove-Item $stage -Recurse -Force }
New-Item -ItemType Directory $stage | Out-Null

Copy-Item (Join-Path $out "Sawyer.gha"), (Join-Path $out "Sawyer.dll") $stage
Copy-Item (Join-Path $PSScriptRoot "manifest.yml") $stage
Copy-Item (Join-Path $root "assets\icon\sawyer-icon-256.png") (Join-Path $stage "icon.png")
Copy-Item (Join-Path $root "LICENSE") (Join-Path $stage "LICENSE.txt")

$yak = "C:\Program Files\Rhino 8\System\Yak.exe"
Push-Location $stage
try {
    & $yak build --platform win --version $version
    if ($LASTEXITCODE -ne 0) { throw "yak build failed." }
} finally { Pop-Location }

Get-ChildItem $stage -Filter *.yak | Move-Item -Destination $artifacts -Force
Get-ChildItem $artifacts -Filter *.yak | ForEach-Object { "Package: $($_.FullName)" }
