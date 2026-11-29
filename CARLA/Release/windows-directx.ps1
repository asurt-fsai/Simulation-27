param([switch]$Install)

$ErrorActionPreference = 'Stop'
$systemDirectory = if ([Environment]::Is64BitProcess) { 'System32' } else { 'Sysnative' }
$systemPath = Join-Path $env:windir $systemDirectory
$required = 'D3DCompiler_43.dll', 'X3DAudio1_7.dll', 'XAPOFX1_5.dll', 'XInput1_3.dll'
$helpUrl = 'https://www.microsoft.com/en-us/download/details.aspx?id=8109'
$repair = "Rerun the ASURT Windows installer and approve the DirectX setup prompt, or install the Microsoft DirectX End-User Runtimes manually ($helpUrl)."

function Get-MissingDirectXFiles {
    $required | Where-Object { !(Test-Path -LiteralPath (Join-Path $systemPath $_) -PathType Leaf) }
}

function Assert-MicrosoftSignature([string]$Path) {
    $signature = Get-AuthenticodeSignature -LiteralPath $Path
    if ($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Subject -notmatch '^CN=Microsoft Corporation,') {
        throw "The Microsoft signature on $(Split-Path -Leaf $Path) could not be verified."
    }
}

$missing = @(Get-MissingDirectXFiles)
if (!$missing.Count) { return }
if (!$Install) {
    throw "Native Windows CARLA requires the legacy DirectX runtime. Missing: $($missing -join ', '). $repair"
}

Write-Host "Installing the Microsoft DirectX End-User Runtimes (June 2010). Missing: $($missing -join ', ')."
$temporary = Join-Path ([IO.Path]::GetTempPath()) ("asurt-directx-" + [Guid]::NewGuid())
$package = Join-Path $temporary 'directx_Jun2010_redist.exe'
$expanded = Join-Path $temporary 'redist'
New-Item -ItemType Directory -Path $expanded -Force | Out-Null
try {
    $url = 'https://download.microsoft.com/download/8/4/a/84a35bf1-dafe-4ae8-82af-ad2ae20b6b14/directx_Jun2010_redist.exe'
    $ProgressPreference = 'SilentlyContinue'
    Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $package -TimeoutSec 300
    Assert-MicrosoftSignature $package
    $extract = Start-Process -FilePath $package -ArgumentList '/Q', ('/T:"{0}"' -f $expanded) -WindowStyle Hidden -Wait -PassThru
    $setup = Join-Path $expanded 'DXSETUP.exe'
    if ($extract.ExitCode -ne 0 -or !(Test-Path -LiteralPath $setup -PathType Leaf)) {
        throw "DirectX redistributable extraction returned $($extract.ExitCode)."
    }
    Assert-MicrosoftSignature $setup

    Write-Host 'Approve the Windows administrator prompt if it appears.'
    $installed = Start-Process -FilePath $setup -ArgumentList '/silent' -WorkingDirectory $expanded -Verb RunAs -WindowStyle Hidden -Wait -PassThru
    if ($installed.ExitCode -eq 3010) {
        throw 'Restart Windows to finish DirectX setup, then rerun the ASURT installer.'
    }
    if ($installed.ExitCode -ne 0) { throw "DirectX setup returned $($installed.ExitCode)." }
    $missing = @(Get-MissingDirectXFiles)
    if ($missing.Count) { throw "DirectX setup left these DLLs missing: $($missing -join ', ')." }
    Write-Host 'Windows CARLA DirectX dependencies verified.'
} catch {
    throw "$($_.Exception.Message) $repair"
} finally {
    Remove-Item -LiteralPath $temporary -Recurse -Force -ErrorAction SilentlyContinue
}
