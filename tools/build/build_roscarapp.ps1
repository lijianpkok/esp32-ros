param(
    [string]$QtRoot = 'E:\APPData\Qt',
    [string]$OutputDirectory = ''
)
$ErrorActionPreference = 'Stop'
$projectDirectory = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if (-not $OutputDirectory) {
    $OutputDirectory = Join-Path $projectDirectory 'outputs\apps\RosCarApp-Qt5'
}
$qtBin = Join-Path $QtRoot '5.15.2\mingw81_64\bin'
$compilerBin = Join-Path $QtRoot 'Tools\mingw810_64\bin'
$qmake = Join-Path $qtBin 'qmake.exe'
$make = Join-Path $compilerBin 'mingw32-make.exe'
foreach ($executable in @($qmake, $make, (Join-Path $compilerBin 'g++.exe'))) {
    if (-not (Test-Path -LiteralPath $executable)) { throw "Missing Qt tool: $executable" }
}
$previousPath = $env:PATH
try {
    $env:PATH = "$qtBin;$compilerBin;$previousPath"
    $version = & $qmake -query QT_VERSION
    if ($LASTEXITCODE -ne 0 -or $version.Trim() -ne '5.15.2') { throw 'Qt 5.15.2 required' }
    $buildDirectory = Join-Path $OutputDirectory 'build'
    $releaseDirectory = Join-Path $OutputDirectory 'release'
    New-Item -ItemType Directory -Path $buildDirectory, $releaseDirectory -Force | Out-Null
    Push-Location -LiteralPath $buildDirectory
    try {
        & $qmake (Join-Path $projectDirectory 'apps\RosCarApp\RosCarApp.pro') -spec win32-g++ 'CONFIG+=release' 'CONFIG-=debug'
        if ($LASTEXITCODE -ne 0) { throw 'qmake failed' }
        & $make '-j2'
        if ($LASTEXITCODE -ne 0) { throw 'RosCarApp build failed' }
        Copy-Item -LiteralPath (Join-Path $buildDirectory 'release\RosCarApp.exe') -Destination $releaseDirectory -Force
        # Deploy the explicit widget-app dependency set from this same Kit.
        # Its windeployqt identifies qwindows.dll as debug and refuses deployment.
        foreach ($library in @('Qt5Core.dll', 'Qt5Gui.dll', 'Qt5Widgets.dll', 'Qt5Network.dll', 'Qt5WebSockets.dll', 'libEGL.dll', 'libGLESv2.dll')) {
            Copy-Item -LiteralPath (Join-Path $qtBin $library) -Destination $releaseDirectory -Force
        }
        foreach ($library in @('libgcc_s_seh-1.dll', 'libstdc++-6.dll', 'libwinpthread-1.dll')) {
            Copy-Item -LiteralPath (Join-Path $compilerBin $library) -Destination $releaseDirectory -Force
        }
        $pluginRoot = Join-Path $QtRoot '5.15.2\mingw81_64\plugins'
        foreach ($pluginGroup in @('platforms', 'imageformats', 'styles', 'bearer')) {
            $pluginDestination = Join-Path $releaseDirectory $pluginGroup
            New-Item -ItemType Directory -Path $pluginDestination -Force | Out-Null
            Get-ChildItem -LiteralPath (Join-Path $pluginRoot $pluginGroup) -Filter '*.dll' |
                ForEach-Object { Copy-Item -LiteralPath $_.FullName -Destination $pluginDestination -Force }
        }
        [IO.File]::WriteAllText((Join-Path $releaseDirectory 'qt.conf'), "[Paths]`nPrefix=.`nPlugins=.`n", [Text.Encoding]::ASCII)
    } finally { Pop-Location }
    Write-Output "PASS RosCarApp Qt $version build and runtime deployment"
    Write-Output "Application: $(Join-Path $releaseDirectory 'RosCarApp.exe')"
} finally { $env:PATH = $previousPath }
