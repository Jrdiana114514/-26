[CmdletBinding()]
param(
    [switch]$Clean,
    [switch]$Flash
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

if ($Clean -and $Flash) {
    throw "-Clean and -Flash cannot be used together."
}

$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")).Path
$projectBytes = [System.Text.Encoding]::UTF8.GetBytes($projectRoot.ToLowerInvariant())
$sha256 = [System.Security.Cryptography.SHA256]::Create()
try {
    $fullHash = [System.BitConverter]::ToString($sha256.ComputeHash($projectBytes))
    $projectHash = $fullHash.Replace("-", "").Substring(0, 16).ToLowerInvariant()
}
finally {
    $sha256.Dispose()
}

# TI ARM Clang and the Rust/MinGW linker used on this machine are unreliable
# when their working tree contains Chinese characters.  Keep the real sources
# in place, but expose them through a stable ASCII-only junction for builds.
$cacheRoot = Join-Path $env:LOCALAPPDATA "mspm0-build"
$workspaceParent = Join-Path $cacheRoot "workspaces"
$workspaceAlias = Join-Path $workspaceParent $projectHash
$cargoTarget = Join-Path (Join-Path $cacheRoot "cargo-target") $projectHash

[void](New-Item -ItemType Directory -Force -Path $workspaceParent)
[void](New-Item -ItemType Directory -Force -Path $cargoTarget)

if (-not (Test-Path -LiteralPath $workspaceAlias)) {
    [void](New-Item -ItemType Junction -Path $workspaceAlias -Target $projectRoot)
}

$aliasItem = Get-Item -LiteralPath $workspaceAlias -Force
$aliasTarget = [string]($aliasItem.Target | Select-Object -First 1)
if ($aliasItem.LinkType -ne "Junction" -or
    -not [string]::Equals(
        [System.IO.Path]::GetFullPath($aliasTarget).TrimEnd("\"),
        [System.IO.Path]::GetFullPath($projectRoot).TrimEnd("\"),
        [System.StringComparison]::OrdinalIgnoreCase
    )) {
    throw "Build alias '$workspaceAlias' exists but does not point to '$projectRoot'."
}

$manifest = Join-Path $workspaceAlias "build_tool\Cargo.toml"
$debugDir = Join-Path $projectRoot "Debug"
$env:CARGO_TARGET_DIR = $cargoTarget

if ($Clean) {
    $normalizedRoot = [System.IO.Path]::GetFullPath($projectRoot).TrimEnd("\")
    $normalizedDebug = [System.IO.Path]::GetFullPath($debugDir).TrimEnd("\")
    if (-not $normalizedDebug.StartsWith(
            "$normalizedRoot\",
            [System.StringComparison]::OrdinalIgnoreCase
        ) -or (Split-Path -Leaf $normalizedDebug) -ne "Debug") {
        throw "Refusing to clean unexpected path '$normalizedDebug'."
    }

    if (Test-Path -LiteralPath $debugDir) {
        Remove-Item -LiteralPath $debugDir -Recurse -Force
    }

    & cargo clean --manifest-path $manifest
    exit $LASTEXITCODE
}

[void](New-Item -ItemType Directory -Force -Path $debugDir)

& cargo build --manifest-path $manifest
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$builder = Join-Path $cargoTarget "debug\mspm0-build.exe"
$env:CARGO_MANIFEST_DIR = Join-Path $workspaceAlias "build_tool"

Push-Location $workspaceAlias
try {
    & $builder
    $buildExitCode = $LASTEXITCODE
}
finally {
    Pop-Location
}

if ($buildExitCode -ne 0) {
    exit $buildExitCode
}

if ($Flash) {
    $dsLite = "C:\ti\ccs2100\ccs\ccs_base\DebugServer\bin\DSLite.exe"
    $targetConfig = Join-Path $workspaceAlias "targetConfigs\MSPM0G3507.ccxml"
    $firmware = Join-Path $workspaceAlias "Debug\empty.hex"

    foreach ($requiredPath in @($dsLite, $targetConfig, $firmware)) {
        if (-not (Test-Path -LiteralPath $requiredPath)) {
            throw "Required flash file not found: '$requiredPath'."
        }
        if ($requiredPath -match '[^\x00-\x7F]') {
            throw "DSLite requires an ASCII-only path, got '$requiredPath'."
        }
    }

    Write-Host "=== MSPM0 Flash (DSLite) ==="
    Write-Host "config   : $targetConfig"
    Write-Host "firmware : $firmware"

    Push-Location $workspaceAlias
    try {
        & $dsLite flash -c $targetConfig -f $firmware
        $flashExitCode = $LASTEXITCODE
    }
    finally {
        Pop-Location
    }

    exit $flashExitCode
}

exit 0
