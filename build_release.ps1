[CmdletBinding()]
param(
    [ValidateSet("Release", "UnsignedTest")]
    [string]$Mode = "Release",

    [string]$CertificateThumbprint = $env:CD1_SIGN_CERT_THUMBPRINT,

    [string]$TimestampServer = "http://timestamp.digicert.com"
)

<#
CD1 v1.5.1 release-security design

Smart App Control evaluates publisher trust before application code runs.
The old bare PyInstaller output was unsigned, so every changed EXE hash could
arrive on another PC as a new, untrusted publisher/file even though it ran on
the build PC. Requesting administrator rights, renaming the file, wrapping it
in a ZIP, or asking users to disable protection would not fix that trust gate.

Rules enforced here for this and all later exports:
1. UnsignedTest is isolated under .build and is never copied to the release
   location. It proves packaging/startup only, not Smart App Control trust.
2. Release fails before packaging unless a currently valid Code Signing EKU
   certificate with an accessible private key is selected.
3. Release uses a stable Python, disables UPX, embeds Windows version metadata,
   and fixes reproducibility inputs so byte changes are explainable.
4. The staged EXE is SHA-256 Authenticode-signed and timestamped, then its
   status and signer thumbprint are verified before an offline smoke test.
5. Only a fully verified signed EXE may replace a same-name release; the old
   file is backed up first. Never weaken Windows security to make a build pass.
#>

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$projectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$workspaceRoot = Split-Path -Parent $projectRoot
$appName = "CD1_SwingLegConsole_20260807_v1.5.1"
$appVersion = "1.5.1"
$appFileVersion = "1.5.1.0"
$releaseFile = Join-Path $workspaceRoot ($appName + ".exe")
$buildRoot = Join-Path $projectRoot ".build\release_exe"
$modeDirectory = if ($Mode -eq "Release") { "signed-staging" } else { "unsigned-test" }
$stageRoot = Join-Path (Join-Path $buildRoot $appVersion) $modeDirectory
$workDirectory = Join-Path $stageRoot "work"
$specDirectory = Join-Path $stageRoot "spec"
$distDirectory = Join-Path $stageRoot "dist"
$stageFile = Join-Path $distDirectory ($appName + ".exe")
$versionFile = Join-Path $projectRoot "resources\windows_version_info.txt"
$runtimeDirectory = Join-Path $workspaceRoot "7"
$runtimeBinary = Join-Path $runtimeDirectory "swing_leg_run"
$runtimeIni = Join-Path $runtimeDirectory "swing_leg_run.ini"
$ecanFile = Join-Path $workspaceRoot "ecan-master.v2.3.7+4d8e15.arm64.2607241515.deb"

function Assert-File([string]$Path, [string]$Description) {
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        throw "Missing $Description`: $Path"
    }
}

function Resolve-BuildPython {
    $candidates = @(
        "D:\SwingLegConsoleEnv\Scripts\python.exe",
        "python.exe",
        "python"
    )
    $seen = @{}
    foreach ($candidate in $candidates) {
        $command = Get-Command $candidate -ErrorAction SilentlyContinue
        if ($null -eq $command) {
            continue
        }
        $path = $command.Source
        if ($seen.ContainsKey($path)) {
            continue
        }
        $seen[$path] = $true
        & $path -c "import sys, PyInstaller, PyQt5, paramiko, xlsxwriter; raise SystemExit(0 if sys.version_info[:2] == (3, 13) else 3)"
        if ($LASTEXITCODE -eq 0) {
            return $path
        }
    }
    throw "A Python 3.13 environment with PyInstaller, PyQt5, paramiko and XlsxWriter is required. Python 3.14 is intentionally excluded from the release build."
}

function Resolve-CodeSigningCertificate([string]$Thumbprint) {
    $normalized = ($Thumbprint -replace "\s", "").ToUpperInvariant()
    if ([string]::IsNullOrWhiteSpace($normalized)) {
        throw "Release signing is mandatory. Set CD1_SIGN_CERT_THUMBPRINT to a trusted code-signing certificate."
    }
    foreach ($store in @("Cert:\CurrentUser\My", "Cert:\LocalMachine\My")) {
        $candidate = Get-Item -LiteralPath (Join-Path $store $normalized) -ErrorAction SilentlyContinue
        if ($null -eq $candidate) {
            continue
        }
        $codeSigningEku = @($candidate.EnhancedKeyUsageList | ForEach-Object { $_.ObjectId.Value }) -contains "1.3.6.1.5.5.7.3.3"
        if (-not $candidate.HasPrivateKey) {
            throw "The selected certificate has no accessible private key."
        }
        if (-not $codeSigningEku) {
            throw "The selected certificate is not valid for code signing."
        }
        if ($candidate.NotBefore -gt (Get-Date) -or $candidate.NotAfter -le (Get-Date)) {
            throw "The selected code-signing certificate is outside its validity period."
        }
        return $candidate
    }
    throw "Code-signing certificate $normalized was not found in CurrentUser or LocalMachine certificate stores."
}

function Invoke-OfflineSmokeTest([string]$Executable) {
    $previousQtPlatform = $env:QT_QPA_PLATFORM
    try {
        $env:QT_QPA_PLATFORM = "offscreen"
        $process = Start-Process -FilePath $Executable -ArgumentList "--offline-smoke-test" -PassThru -WindowStyle Hidden
        if (-not $process.WaitForExit(30000)) {
            $process.Kill()
            throw "Offline smoke test exceeded 30 seconds."
        }
        if ($process.ExitCode -ne 0) {
            throw "Offline smoke test failed with exit code $($process.ExitCode)."
        }
    }
    finally {
        $env:QT_QPA_PLATFORM = $previousQtPlatform
    }
}

Assert-File $runtimeBinary "embedded Runtime7 binary"
Assert-File $runtimeIni "embedded Runtime7 INI"
Assert-File $ecanFile "embedded ECAN package"
Assert-File $versionFile "Windows version resource"

$versionResourceSource = Get-Content -Raw -LiteralPath $versionFile
foreach ($requiredVersionText in @(
    "FileVersion', u'$appFileVersion'",
    "OriginalFilename', u'$appName.exe'",
    "ProductVersion', u'$appVersion'"
)) {
    if (-not $versionResourceSource.Contains($requiredVersionText)) {
        throw "Windows version resource does not match release $appVersion`: missing $requiredVersionText"
    }
}

$appSource = Get-Content -Raw -LiteralPath (Join-Path $projectRoot "app.py")
if (-not $appSource.Contains("app.setApplicationVersion(`"$appVersion-cd1-runtime7`")")) {
    throw "app.py application version does not match release $appVersion."
}

$certificate = $null
if ($Mode -eq "Release") {
    # Fail before packaging so an unsigned file can never be mistaken for a release.
    $certificate = Resolve-CodeSigningCertificate $CertificateThumbprint
}

$python = Resolve-BuildPython
New-Item -ItemType Directory -Force -Path $stageRoot | Out-Null

# PyInstaller documents both values as the controls for repeatable Windows
# bundles. Stable unsigned bytes make internal comparisons meaningful.
$previousHashSeed = $env:PYTHONHASHSEED
$previousSourceDateEpoch = $env:SOURCE_DATE_EPOCH
try {
    $env:PYTHONHASHSEED = "1"
    $env:SOURCE_DATE_EPOCH = "1786291200"
    $arguments = @(
        "-m", "PyInstaller",
        "--noconfirm", "--clean", "--onefile", "--noconsole", "--noupx",
        "--name", $appName,
        "--icon", (Join-Path $projectRoot "resources\app.ico"),
        "--version-file", $versionFile,
        "--add-data", ((Join-Path $projectRoot "resources") + ";resources"),
        "--add-data", ((Join-Path $projectRoot "payload") + ";payload"),
        "--add-data", ($runtimeDirectory + ";7"),
        "--add-data", ($ecanFile + ";resources"),
        "--paths", $projectRoot,
        "--workpath", $workDirectory,
        "--specpath", $specDirectory,
        "--distpath", $distDirectory,
        (Join-Path $projectRoot "app.py")
    )
    & $python @arguments
    if ($LASTEXITCODE -ne 0) {
        throw "PyInstaller failed with exit code $LASTEXITCODE."
    }
}
finally {
    $env:PYTHONHASHSEED = $previousHashSeed
    $env:SOURCE_DATE_EPOCH = $previousSourceDateEpoch
}

Assert-File $stageFile "staged executable"

if ($Mode -eq "UnsignedTest") {
    $unsignedStatus = (Get-AuthenticodeSignature -LiteralPath $stageFile).Status
    if ($unsignedStatus -ne "NotSigned") {
        throw "Unsigned test artifact has unexpected signature status: $unsignedStatus"
    }
    Invoke-OfflineSmokeTest $stageFile
    Write-Host "Unsigned local test passed: $stageFile"
    Write-Warning "This file is not a distributable release and will be blocked by Smart App Control."
    exit 0
}

$signature = Set-AuthenticodeSignature `
    -LiteralPath $stageFile `
    -Certificate $certificate `
    -HashAlgorithm SHA256 `
    -TimestampServer $TimestampServer
if ($signature.Status -ne "Valid") {
    throw "Authenticode signing failed: $($signature.Status) $($signature.StatusMessage)"
}

$verifiedSignature = Get-AuthenticodeSignature -LiteralPath $stageFile
if ($verifiedSignature.Status -ne "Valid") {
    throw "Post-sign verification failed: $($verifiedSignature.Status) $($verifiedSignature.StatusMessage)"
}
if ($verifiedSignature.SignerCertificate.Thumbprint -ne $certificate.Thumbprint) {
    throw "Post-sign certificate thumbprint does not match the selected certificate."
}

Invoke-OfflineSmokeTest $stageFile

if (Test-Path -LiteralPath $releaseFile -PathType Leaf) {
    $backupDirectory = Join-Path $buildRoot "release_backups"
    New-Item -ItemType Directory -Force -Path $backupDirectory | Out-Null
    $stamp = Get-Date -Format "yyyyMMdd-HHmmss"
    $backupFile = Join-Path $backupDirectory ($appName + ".previous-backup-" + $stamp + ".exe")
    Copy-Item -LiteralPath $releaseFile -Destination $backupFile
    Write-Host "Previous v1.5.1 preserved: $backupFile"
}

Copy-Item -LiteralPath $stageFile -Destination $releaseFile -Force
$publishedSignature = Get-AuthenticodeSignature -LiteralPath $releaseFile
if ($publishedSignature.Status -ne "Valid") {
    throw "Published file signature verification failed: $($publishedSignature.Status)"
}
$digest = (Get-FileHash -Algorithm SHA256 -LiteralPath $releaseFile).Hash
Set-Content -LiteralPath ($releaseFile + ".sha256.txt") -Encoding ascii -Value ("$digest  " + [IO.Path]::GetFileName($releaseFile))
Write-Host "Signed release published: $releaseFile"
Write-Host "SHA256: $digest"
