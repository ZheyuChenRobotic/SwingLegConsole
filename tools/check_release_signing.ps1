[CmdletBinding()]
param(
    [string]$CertificateThumbprint = $env:CD1_SIGN_CERT_THUMBPRINT,
    [switch]$Json
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

# This check intentionally inspects only public certificate metadata and the
# provider's HasPrivateKey flag. It never exports, reads, or prints private-key
# bytes/PINs. Smart App Control needs a trusted publisher identity; granting
# administrator rights or disabling protection is not an acceptable substitute.
$projectRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$workspaceRoot = Split-Path -Parent $projectRoot
$releaseFile = Join-Path $workspaceRoot "CD1_SwingLegConsole_20260807_v1.5.1.exe"
$codeSigningEku = "1.3.6.1.5.5.7.3.3"

function Test-LocalCertificateChain([System.Security.Cryptography.X509Certificates.X509Certificate2]$Certificate) {
    $chain = [System.Security.Cryptography.X509Certificates.X509Chain]::new()
    try {
        # This is an offline preflight. Authenticode verification after signing
        # remains the authoritative release gate and may perform online checks.
        $chain.ChainPolicy.RevocationMode = [System.Security.Cryptography.X509Certificates.X509RevocationMode]::NoCheck
        $valid = $chain.Build($Certificate)
        $statuses = @($chain.ChainStatus | ForEach-Object { $_.Status.ToString() })
        return [pscustomobject]@{
            Valid = [bool]$valid
            Status = if ($statuses.Count -eq 0) { @("NoError") } else { $statuses }
        }
    }
    finally {
        $chain.Dispose()
    }
}

$normalizedRequested = ($CertificateThumbprint -replace "\s", "").ToUpperInvariant()
$allCandidates = @()
foreach ($store in @("Cert:\CurrentUser\My", "Cert:\LocalMachine\My")) {
    foreach ($certificate in @(Get-ChildItem -LiteralPath $store -ErrorAction SilentlyContinue)) {
        $ekuValues = @($certificate.EnhancedKeyUsageList | ForEach-Object { $_.ObjectId.Value })
        if ($ekuValues -notcontains $codeSigningEku) {
            continue
        }
        $chain = Test-LocalCertificateChain $certificate
        $allCandidates += [pscustomobject]@{
            Store = $store
            Subject = $certificate.Subject
            Thumbprint = $certificate.Thumbprint
            NotBefore = $certificate.NotBefore.ToString("o")
            NotAfter = $certificate.NotAfter.ToString("o")
            HasPrivateKey = [bool]$certificate.HasPrivateKey
            TimeValid = [bool]($certificate.NotBefore -le (Get-Date) -and $certificate.NotAfter -gt (Get-Date))
            LocalChainValid = $chain.Valid
            LocalChainStatus = $chain.Status
            Requested = [bool](-not [string]::IsNullOrWhiteSpace($normalizedRequested) -and $certificate.Thumbprint -eq $normalizedRequested)
            Ready = [bool](
                $certificate.HasPrivateKey -and
                $certificate.NotBefore -le (Get-Date) -and
                $certificate.NotAfter -gt (Get-Date) -and
                $chain.Valid
            )
        }
    }
}

$selected = @(
    if (-not [string]::IsNullOrWhiteSpace($normalizedRequested)) {
        $allCandidates | Where-Object Thumbprint -eq $normalizedRequested
    } else {
        $allCandidates | Where-Object Ready
    }
)
$readySelected = @($selected | Where-Object Ready)

$existingRelease = if (Test-Path -LiteralPath $releaseFile -PathType Leaf) {
    $signature = Get-AuthenticodeSignature -LiteralPath $releaseFile
    [pscustomobject]@{
        Path = $releaseFile
        Status = $signature.Status.ToString()
        SignerSubject = if ($null -eq $signature.SignerCertificate) { $null } else { $signature.SignerCertificate.Subject }
        SHA256 = (Get-FileHash -Algorithm SHA256 -LiteralPath $releaseFile).Hash
    }
} else {
    [pscustomobject]@{
        Path = $releaseFile
        Status = "Missing"
        SignerSubject = $null
        SHA256 = $null
    }
}

$result = [pscustomobject]@{
    Ready = [bool]($selected.Count -gt 0 -and $readySelected.Count -gt 0)
    RequestedThumbprint = if ([string]::IsNullOrWhiteSpace($normalizedRequested)) { $null } else { $normalizedRequested }
    AuthenticodeCmdletsAvailable = [bool](
        $null -ne (Get-Command Set-AuthenticodeSignature -ErrorAction SilentlyContinue) -and
        $null -ne (Get-Command Get-AuthenticodeSignature -ErrorAction SilentlyContinue)
    )
    Candidates = $allCandidates
    ExistingRelease = $existingRelease
    NextCommand = if ($selected.Count -gt 0 -and $readySelected.Count -gt 0) {
        "set CD1_SIGN_CERT_THUMBPRINT=" + $readySelected[0].Thumbprint + " && build_exe.bat"
    } else {
        $null
    }
}

if ($Json) {
    $result | ConvertTo-Json -Depth 6
} else {
    Write-Host "CD1 v1.5.1 signing preflight"
    Write-Host "Existing release: $($result.ExistingRelease.Status)"
    Write-Host "Code-signing candidates: $($allCandidates.Count)"
    foreach ($candidate in $allCandidates) {
        Write-Host ("- Ready={0} Store={1} Subject={2} Thumbprint={3} ValidUntil={4} PrivateKey={5} Chain={6}" -f `
            $candidate.Ready, $candidate.Store, $candidate.Subject, $candidate.Thumbprint, `
            $candidate.NotAfter, $candidate.HasPrivateKey, $candidate.LocalChainValid)
    }
    if ($result.Ready) {
        Write-Host "READY: a locally trusted code-signing certificate with an accessible private key is available."
        Write-Host "Next: $($result.NextCommand)"
    } else {
        Write-Warning "NOT READY: install a publicly trusted Code Signing certificate (including its private key or USB-token provider), then run this check again."
        Write-Warning "No private-key bytes or passwords are read or printed by this check."
    }
}

if (-not $result.AuthenticodeCmdletsAvailable) {
    exit 3
}
if (-not $result.Ready) {
    exit 2
}
exit 0
