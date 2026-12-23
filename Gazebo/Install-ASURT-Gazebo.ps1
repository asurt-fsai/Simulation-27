param(
    [ValidatePattern('^[A-Za-z0-9_.-]+$')]
    [string]$Distribution = 'Ubuntu-22.04',
    [switch]$CheckOnly,
    [switch]$NoShortcuts
)

$ErrorActionPreference = 'Stop'
if ([Environment]::OSVersion.Platform -ne [PlatformID]::Win32NT) {
    throw 'Start this installer on the Windows host. Run Install-ASURT-Gazebo.sh on Ubuntu.'
}
if ([System.Runtime.InteropServices.RuntimeInformation]::OSArchitecture.ToString() -ne 'X64') {
    throw 'The Gazebo Linux runtime requires an x64 Windows PC.'
}
$build = (Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows NT\CurrentVersion').CurrentBuildNumber
if ([int]$build -lt 19044) {
    throw 'Update Windows to a version with WSLg support. Windows 11 or Windows 10 build 19044 or newer is required.'
}

$systemDirectory = Join-Path $env:SystemRoot 'System32'
if ([Environment]::Is64BitOperatingSystem -and ![Environment]::Is64BitProcess) {
    $systemDirectory = Join-Path $env:SystemRoot 'Sysnative'
}
$wsl = Join-Path $systemDirectory 'wsl.exe'
function Read-Wsl {
    $result = (& $wsl @args 2>$null | Out-String) -replace "\x00", ''
    if ($LASTEXITCODE -ne 0) { return $null }
    return $result.Trim()
}

$distributions = $null
$status = $null
if (Test-Path -LiteralPath $wsl) {
    $distributions = Read-Wsl --list --quiet
    $status = Read-Wsl --status
}
if (!$status -and !$distributions) {
    if ($CheckOnly) { throw 'WSL is unavailable. Run the installer without -CheckOnly to set it up.' }
    if (!(Test-Path -LiteralPath $wsl)) {
        $powershell = Join-Path $systemDirectory 'WindowsPowerShell/v1.0/powershell.exe'
        $command = '$ErrorActionPreference="Stop"; Enable-WindowsOptionalFeature -Online -FeatureName Microsoft-Windows-Subsystem-Linux,VirtualMachinePlatform -All -NoRestart | Out-Null'
        $encoded = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($command))
        $setup = Start-Process -FilePath $powershell -ArgumentList '-NoProfile','-EncodedCommand',$encoded -Verb RunAs -Wait -PassThru
    } else {
        $setup = Start-Process -FilePath $wsl -ArgumentList '--install','--no-distribution' -Verb RunAs -Wait -PassThru
    }
    if ($setup.ExitCode -notin 0,3010) {
        throw "WSL setup returned $($setup.ExitCode). Check virtualization support and Windows Update."
    }
    if ($setup.ExitCode -eq 3010 -or !(Test-Path -LiteralPath $wsl) -or !(Read-Wsl --status)) {
        Write-Host 'Restart Windows, then rerun this installer to finish WSL setup.'
        exit 3010
    }
    $distributions = Read-Wsl --list --quiet
}

if ((($distributions -split '\r?\n') | ForEach-Object { $_.Trim() }) -notcontains $Distribution) {
    if ($CheckOnly) { throw "$Distribution is not installed." }
    if ($Distribution -ne 'Ubuntu-22.04') { throw 'Use Ubuntu-22.04 for a fresh installation.' }
    & $wsl --install --distribution $Distribution --no-launch
    if ($LASTEXITCODE -notin 0,3010) {
        & $wsl --install --distribution $Distribution --web-download --no-launch
    }
    if ($LASTEXITCODE -eq 3010) {
        Write-Host 'Restart Windows, then rerun the installer to continue.'
        exit 3010
    }
    if ($LASTEXITCODE -ne 0) { throw "Ubuntu installation returned $LASTEXITCODE." }
    Write-Host 'Finish the Ubuntu username and password prompts, then type exit in its shell.'
    & $wsl --distribution $Distribution
    if ($LASTEXITCODE -ne 0) { throw 'Set up the Ubuntu user before rerunning the installer.' }
}

$kernel = Read-Wsl --distribution $Distribution --exec uname -r
if ($kernel -notmatch 'WSL2|microsoft-standard') {
    throw "$Distribution must use WSL2. Run wsl --set-version $Distribution 2 and rerun."
}
$osRelease = Read-Wsl --distribution $Distribution --exec cat /etc/os-release
$arch = Read-Wsl --distribution $Distribution --exec uname -m
if ($osRelease -notmatch '(?m)^ID="?ubuntu"?\r?$' -or
    $osRelease -notmatch '(?m)^VERSION_ID="?22\.04"?\r?$' -or $arch -ne 'x86_64') {
    throw 'Select an x86-64 Ubuntu 22.04 WSL distribution.'
}
$userId = Read-Wsl --distribution $Distribution --exec id -u
$linuxHome = Read-Wsl --distribution $Distribution --exec printenv HOME
if ($userId -notmatch '^[1-9][0-9]*$' -or $linuxHome -notmatch '^/[A-Za-z0-9_. /-]+$') {
    throw 'Set the default Ubuntu user to your regular Linux account, then rerun.'
}
$display = Read-Wsl --distribution $Distribution --exec printenv DISPLAY
& $wsl --distribution $Distribution --exec /usr/bin/test -d /mnt/wslg
if (!$display -or $LASTEXITCODE -ne 0) {
    throw 'WSLg is unavailable. Run wsl --update, close the distro after saving your work, then rerun.'
}
$prefix = "$linuxHome/.local/share/asurt-gazebo"
$launcher = "$prefix/bin/asurt-gazebo"
if (!$CheckOnly) {
    $root = Join-Path $env:LOCALAPPDATA 'ASURT Gazebo'
    New-Item -ItemType Directory -Path $root -Force | Out-Null
    $download = Join-Path $root ([Guid]::NewGuid().ToString('N'))
    New-Item -ItemType Directory -Path $download | Out-Null
    try {
        $script = Join-Path $download 'Install-ASURT-Gazebo.sh'
        $linuxInstallerBase64 = '@GAZEBO_LINUX_INSTALLER_BASE64@'
        if ($linuxInstallerBase64.StartsWith('@')) {
            $sourceShell = Join-Path $PSScriptRoot 'Install-ASURT-Gazebo.sh'
            Copy-Item -LiteralPath $sourceShell -Destination $script
            $localArchive = Join-Path $PSScriptRoot 'ASURT-Gazebo-Linux-x64.tar.gz'
            if (Test-Path -LiteralPath $localArchive) { Copy-Item -LiteralPath $localArchive -Destination $download }
        } else {
            [IO.File]::WriteAllBytes($script, [Convert]::FromBase64String($linuxInstallerBase64))
        }
        $entry = Read-Wsl --distribution $Distribution --exec wslpath -u $script.Replace('\','/')
        if (!$entry) { throw 'WSL could not access the Linux installer staged by Windows.' }
        & $wsl --distribution $Distribution --exec /bin/bash $entry --prefix $prefix --no-shortcuts
        if ($LASTEXITCODE -ne 0) { throw 'Gazebo setup did not finish. Review the Linux installer output and rerun.' }
    } finally {
        Remove-Item -LiteralPath $download -Recurse -Force
    }
}

& $wsl --distribution $Distribution --exec /bin/bash $launcher --check --check-display
if ($LASTEXITCODE -ne 0) { throw 'Gazebo dependency checks did not pass inside WSL.' }
if (!$CheckOnly -and !$NoShortcuts) {
    $shell = New-Object -ComObject WScript.Shell
    foreach ($folder in @([Environment]::GetFolderPath('Desktop'), [Environment]::GetFolderPath('Programs'))) {
        if (!$folder) { continue }
        $shortcut = $shell.CreateShortcut((Join-Path $folder 'ASURT Gazebo System Manager.lnk'))
        $shortcut.TargetPath = Join-Path $env:SystemRoot 'System32/wsl.exe'
        $shortcut.Arguments = '--distribution "{0}" --exec /bin/bash "{1}"' -f $Distribution,$launcher
        $shortcut.WindowStyle = 7
        $shortcut.Save()
    }
}
Write-Host "ASURT Gazebo is ready in $Distribution."
