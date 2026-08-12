[CmdletBinding()]
param(
    [ValidateSet("Release", "UnsignedTest")]
    [string]$Mode = "Release",

    [string]$CertificateThumbprint = $env:CD1_SIGN_CERT_THUMBPRINT,

    [string]$TimestampServer = "http://timestamp.digicert.com",

    [ValidateSet("1.6", "2.0", "2.1", "2.2", "2.3")]
    [string]$AppVersion = "2.3",

    [string]$RuntimeDirectory = "",

    [string]$OutputDirectory = "",

    [switch]$PublishUnsigned
)

<#
CD1 dual-runtime release-security design

Smart App Control evaluates publisher trust before application code runs.
The old bare PyInstaller output was unsigned, so every changed EXE hash could
arrive on another PC as a new, untrusted publisher/file even though it ran on
the build PC. Requesting administrator rights, renaming the file, wrapping it
in a ZIP, or asking users to disable protection would not fix that trust gate.

Rules enforced here for this and all later exports:
1. UnsignedTest is isolated under .build by default. It may be copied to a
   user-selected local output only when -PublishUnsigned is explicitly passed;
   that proves packaging/startup only, not Smart App Control trust.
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
$appName = "CD1_SwingLegConsole_20260807_v$AppVersion"
$appFileVersion = "$AppVersion.0.0"
if ([string]::IsNullOrWhiteSpace($RuntimeDirectory)) {
    $RuntimeDirectory = if ($AppVersion -eq "2.3") {
        Join-Path (Split-Path -Parent $workspaceRoot) "7"
    }
    else {
        Join-Path $workspaceRoot "7"
    }
}
if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
    $OutputDirectory = $workspaceRoot
}
$RuntimeDirectory = [IO.Path]::GetFullPath($RuntimeDirectory)
$OutputDirectory = [IO.Path]::GetFullPath($OutputDirectory)
$releaseFile = Join-Path $OutputDirectory ($appName + ".exe")
$buildRoot = Join-Path $projectRoot ".build\release_exe"
$modeDirectory = if ($Mode -eq "Release") { "signed-staging" } else { "unsigned-test" }
$stageRoot = Join-Path (Join-Path $buildRoot $AppVersion) $modeDirectory
$workDirectory = Join-Path $stageRoot "work"
$specDirectory = Join-Path $stageRoot "spec"
$distDirectory = Join-Path $stageRoot "dist"
$stageFile = Join-Path $distDirectory ($appName + ".exe")
$versionFile = Join-Path $stageRoot "windows_version_info.txt"
$runtimeHook = Join-Path $stageRoot "cd1_build_identity_hook.py"
$runtimeBinary = Join-Path $RuntimeDirectory "swing_leg_run"
$runtimeIni = Join-Path $RuntimeDirectory "swing_leg_run.ini"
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
$expectedRuntimeHashes = @{
    # Desktop\7 build dated 2026-08-11. This Runtime7 keeps ECAN
    # initialization but removes the vendor 5s..1s pre-motion countdown.
    "2.3" = "2B630ACAA26261990BE5FE0E0F9E4D92800A85356392F3F32C0E3630E74D0C21"
}
if ($expectedRuntimeHashes.ContainsKey($AppVersion)) {
    $actualRuntimeHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $runtimeBinary).Hash
    if ($actualRuntimeHash -ne $expectedRuntimeHashes[$AppVersion]) {
        throw ("Runtime7 hash mismatch for v{0}. Expected {1}, observed {2}. Use C:\Users\01-05-0322\Desktop\7 and do not substitute the v2.2 countdown build." -f $AppVersion, $expectedRuntimeHashes[$AppVersion], $actualRuntimeHash)
    }
}
$appSource = Get-Content -Raw -LiteralPath (Join-Path $projectRoot "app.py")
if (-not $appSource.Contains("CD1_BUNDLED_APP_VERSION")) {
    throw "app.py does not consume the build identity runtime hook."
}

$certificate = $null
if ($Mode -eq "Release") {
    # Fail before packaging so an unsigned file can never be mistaken for a release.
    $certificate = Resolve-CodeSigningCertificate $CertificateThumbprint
}

$python = Resolve-BuildPython
New-Item -ItemType Directory -Force -Path $stageRoot | Out-Null
$parts = $AppVersion.Split(".")
$major = [int]$parts[0]
$minor = [int]$parts[1]
$versionResourceSource = @"
# UTF-8
VSVersionInfo(
  ffi=FixedFileInfo(
    filevers=($major, $minor, 0, 0),
    prodvers=($major, $minor, 0, 0),
    mask=0x3f,
    flags=0x0,
    OS=0x40004,
    fileType=0x1,
    subtype=0x0,
    date=(0, 0)
  ),
  kids=[
    StringFileInfo([
      StringTable(
        u'080404B0',
        [
          StringStruct(u'CompanyName', u'SwingLegRobotTools'),
          StringStruct(u'FileDescription', u'CD1 Joint Test Console'),
          StringStruct(u'FileVersion', u'$appFileVersion'),
          StringStruct(u'InternalName', u'CD1_SwingLegConsole'),
          StringStruct(u'LegalCopyright', u'Copyright (c) 2026'),
          StringStruct(u'OriginalFilename', u'$appName.exe'),
          StringStruct(u'ProductName', u'CD1 Joint Test Console'),
          StringStruct(u'ProductVersion', u'$AppVersion')
        ]
      )
    ]),
    VarFileInfo([VarStruct(u'Translation', [2052, 1200])])
  ]
)
"@
Set-Content -LiteralPath $versionFile -Encoding utf8 -Value $versionResourceSource
Set-Content -LiteralPath $runtimeHook -Encoding utf8 -Value @(
    "import os",
    "os.environ['CD1_BUNDLED_APP_VERSION'] = '$AppVersion'"
)
Assert-File $versionFile "generated Windows version resource"
Assert-File $runtimeHook "generated application-version runtime hook"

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
        "--runtime-hook", $runtimeHook,
        "--add-data", ((Join-Path $projectRoot "resources") + ";resources"),
        "--add-data", ((Join-Path $projectRoot "payload") + ";payload"),
        "--add-data", ($runtimeBinary + ";7"),
        "--add-data", ($runtimeIni + ";7"),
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
    if ($PublishUnsigned) {
        New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
        Copy-Item -LiteralPath $stageFile -Destination $releaseFile -Force
        $digest = (Get-FileHash -Algorithm SHA256 -LiteralPath $releaseFile).Hash
        Write-Host "User-authorized unsigned build copied to: $releaseFile"
        Write-Host "SHA256: $digest"
    }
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
    Write-Host "Previous $AppVersion preserved: $backupFile"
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
