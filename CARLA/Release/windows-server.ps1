param(
    [Parameter(Mandatory)][ValidateSet('start','stop','ready')][string]$Action,
    [Parameter(Mandatory)][string]$Runtime,
    [string]$Map='/Game/Carla/Maps/FlatAsphalt',
    [string]$Identity
)
$ErrorActionPreference='Stop'
$exe=(Resolve-Path -LiteralPath (Join-Path $Runtime 'WindowsNoEditor/CarlaUE4/Binaries/Win64/CarlaUE4-Win64-Shipping.exe')).ProviderPath
if ($Action -eq 'start') {
    if ($Map -notmatch '^/Game/(?:[A-Za-z0-9_]+/)+[A-Za-z0-9_]+$') { throw 'Invalid map package path.' }
    & (Join-Path $PSScriptRoot 'windows-directx.ps1')
    if (Get-NetTCPConnection -State Listen -ErrorAction SilentlyContinue | Where-Object LocalPort -in 2100,2101,2102) {
        throw 'CARLA ports 2100–2102 are in use.'
    }
    $section='[/Script/EngineSettings.GameMapsSettings]'
    $defaults="-ini:Engine:${section}:GameDefaultMap=$Map,${section}:ServerDefaultMap=$Map"
    # Load the render settings from a dedicated user config so the Windows
    # Shipping build applies them before creating any tagged mesh proxies.
    $userDir=Join-Path $env:LOCALAPPDATA 'ASURT/NativeCARLA'
    $engineIni=Join-Path $userDir 'Saved/Config/WindowsNoEditor/Engine.ini'
    if (!(Test-Path -LiteralPath $engineIni)) {
        New-Item -ItemType Directory -Path (Split-Path -Parent $engineIni) -Force | Out-Null
        Set-Content -LiteralPath $engineIni -Encoding Ascii -Value @(
            '[ConsoleVariables]',
            'AllowAsyncRenderThreadUpdates=0',
            'AllowAsyncRenderThreadUpdatesDuringGamethreadUpdates=0'
        )
    }
    $arguments=@($Map,$defaults,('-UserDir="{0}"' -f $userDir),'-RenderOffScreen','-quality-level=Low','-unattended','-nosplash','-nosound',
                 '-carla-rpc-port=2100','-carla-streaming-port=2101','-carla-secondary-port=2102')
    $process=Start-Process -FilePath $exe -ArgumentList $arguments -WorkingDirectory (Split-Path -Parent $exe) -WindowStyle Hidden -PassThru
    "$($process.Id):$($process.StartTime.ToUniversalTime().Ticks)"
    exit
}
if ($Identity -notmatch '^([0-9]+):([0-9]+)$') { throw 'Missing simulator process identity.' }
$process=Get-Process -Id ([int]$Matches[1]) -ErrorAction SilentlyContinue
$owned=$process -and $process.Path -eq $exe -and $process.StartTime.ToUniversalTime().Ticks -eq [long]$Matches[2]
if ($Action -eq 'ready') {
    if ($owned) {exit 0}
    exit 1
}
if ($owned) {
    Stop-Process -InputObject $process -ErrorAction Stop
    if (!$process.WaitForExit(20000)) { throw 'The previous Windows CARLA server is still shutting down.' }
}
