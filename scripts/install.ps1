$ErrorActionPreference = "Stop"

$Repo = "jshph/verge"
$BinName = "verge"
$Target = "x86_64-pc-windows-msvc"
$InstallDir = if ($env:VERGE_INSTALL_DIR) { $env:VERGE_INSTALL_DIR } else { Join-Path $env:LOCALAPPDATA "verge\bin" }
$RequestedVersion = if ($env:VERGE_VERSION) { $env:VERGE_VERSION } else { "latest" }

function Resolve-VergeVersion {
    param([string]$Version)
    if ($Version -eq "latest") {
        $headers = @{ "User-Agent" = "verge-installer" }
        $release = Invoke-RestMethod -Uri "https://api.github.com/repos/$Repo/releases/latest" -Headers $headers
        if (-not $release.tag_name) {
            throw "Could not determine latest release tag from GitHub."
        }
        return [string]$release.tag_name
    }
    if ($Version.StartsWith("v")) {
        return $Version
    }
    return "v$Version"
}

$Tag = Resolve-VergeVersion -Version $RequestedVersion
$Archive = "$BinName-$Tag-$Target.zip"
$BaseUrl = "https://github.com/$Repo/releases/download/$Tag"

$TmpDir = Join-Path ([System.IO.Path]::GetTempPath()) ("verge-install-" + [System.Guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $TmpDir -Force | Out-Null

try {
    Write-Host "Installing $BinName $Tag ($Target)..."

    $ArchivePath = Join-Path $TmpDir $Archive
    $SumsPath = Join-Path $TmpDir "SHA256SUMS.txt"

    Invoke-WebRequest -Uri "$BaseUrl/$Archive" -OutFile $ArchivePath
    Invoke-WebRequest -Uri "$BaseUrl/SHA256SUMS.txt" -OutFile $SumsPath

    $ExpectedSha = $null
    foreach ($line in (Get-Content -Path $SumsPath)) {
        $trimmed = $line.Trim()
        if (-not $trimmed) { continue }
        $parts = $trimmed -split '\s+'
        if ($parts.Length -ge 2 -and $parts[1] -eq $Archive) {
            $ExpectedSha = $parts[0].ToLowerInvariant()
            break
        }
    }

    if (-not $ExpectedSha) {
        throw "Checksum for $Archive not found in SHA256SUMS.txt."
    }

    $ActualSha = (Get-FileHash -Path $ArchivePath -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($ActualSha -ne $ExpectedSha) {
        throw "SHA256 mismatch for ${Archive}: expected $ExpectedSha, got $ActualSha"
    }
    Write-Host "Verified SHA256 checksum."

    $ExtractDir = Join-Path $TmpDir "extract"
    Expand-Archive -Path $ArchivePath -DestinationPath $ExtractDir -Force

    $ExtractedBin = Join-Path $ExtractDir "$BinName-$Tag-$Target\$BinName.exe"
    if (-not (Test-Path $ExtractedBin)) {
        $found = Get-ChildItem -Path $ExtractDir -Filter "$BinName.exe" -Recurse | Select-Object -First 1
        if (-not $found) {
            throw "Could not locate $BinName.exe inside $Archive."
        }
        $ExtractedBin = $found.FullName
    }

    New-Item -ItemType Directory -Path $InstallDir -Force | Out-Null
    $DestPath = Join-Path $InstallDir "$BinName.exe"
    Copy-Item -Path $ExtractedBin -Destination $DestPath -Force

    $UserPath = [Environment]::GetEnvironmentVariable("Path", "User")
    $NormalizedInstallDir = $InstallDir.TrimEnd('\').ToLowerInvariant()
    $PathEntries = @()
    if ($UserPath) {
        $PathEntries = $UserPath -split ';' | Where-Object { $_.Trim() -ne "" }
    }
    $AlreadyInPath = $false
    foreach ($entry in $PathEntries) {
        if ($entry.Trim().TrimEnd('\').ToLowerInvariant() -eq $NormalizedInstallDir) {
            $AlreadyInPath = $true
            break
        }
    }

    if (-not $AlreadyInPath) {
        $NewUserPath = if ($UserPath) { "$UserPath;$InstallDir" } else { $InstallDir }
        [Environment]::SetEnvironmentVariable("Path", $NewUserPath, "User")
        Write-Host "Added $InstallDir to your User PATH (restart your terminal for new shells to pick it up)."
    }

    if (($env:Path -split ';' | Where-Object { $_.Trim().TrimEnd('\').ToLowerInvariant() -eq $NormalizedInstallDir }).Count -eq 0) {
        $env:Path = "$InstallDir;$env:Path"
    }

    Write-Host "Installed $BinName to $DestPath"
    & $DestPath --version
}
finally {
    if (Test-Path $TmpDir) {
        Remove-Item -Path $TmpDir -Recurse -Force -ErrorAction SilentlyContinue
    }
}
