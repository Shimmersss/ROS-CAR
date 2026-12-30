# Windows PowerShell launcher for the real-map Webots 3D field simulation (PR #49 layout).
# Mirrors scripts/run_field_sim.sh (supports -Smoke). Never connects to the physical car.
param(
    [switch]$Smoke,
    [string]$MapPath = $(if ($env:FIELD_MAP) { $env:FIELD_MAP } else { "" }),
    [string]$Name = $(if ($env:FIELD_NAME) { $env:FIELD_NAME } else { "roscar-field" }),
    [int]$BridgePort = $(if ($env:FIELD_BRIDGE_PORT) { [int]$env:FIELD_BRIDGE_PORT } else { 18773 }),
    [int]$PagePort = $(if ($env:FIELD_PORT) { [int]$env:FIELD_PORT } else { 8790 }),
    [string[]]$WebotsArgs = @()
)

$ErrorActionPreference = "Stop"
$Root = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
Set-Location $Root

# Locate Webots R2025a
$Webots = if ($env:WEBOTS_EXE) { $env:WEBOTS_EXE } else { "E:\Webots\msys64\mingw64\bin\webots.exe" }
if (-not (Test-Path $Webots)) {
    $cmd = Get-Command webots.exe -ErrorAction SilentlyContinue
    if ($cmd) { $Webots = $cmd.Source } else { throw "Webots not found: $Webots (set WEBOTS_EXE to override)" }
}

# Locate Docker CLI and ensure its companion tools (credential helper, etc.) are on PATH
$Docker = (Get-Command docker.exe -ErrorAction SilentlyContinue).Source
if (-not $Docker) { $Docker = "E:\Docker\Docker\resources\bin\docker.exe" }
if (-not (Test-Path $Docker)) { throw "Docker CLI not found: $Docker" }
$DockerBin = Split-Path -Parent $Docker
if ($env:PATH -notlike "*$DockerBin*") { $env:PATH = "$DockerBin;$env:PATH" }

# Locate project Python venv
$Py = Join-Path $Root ".venv\Scripts\python.exe"
if (-not (Test-Path $Py)) { throw "Missing .venv Python: $Py" }

# Default real-scan map delivered by PR #49
$DefaultMap = Join-Path $Root "simulation\maps\field\indoor_outdoor_both_doors_edited.yaml"
$ResolvedMap = if ($MapPath) { (Resolve-Path $MapPath).Path } else { $DefaultMap }
$ResolvedPcd = [System.IO.Path]::ChangeExtension($ResolvedMap, ".pcd")

$Missing = @()
if (-not (Test-Path $ResolvedMap)) { $Missing += $ResolvedMap }
if (-not (Test-Path $ResolvedPcd)) { $Missing += $ResolvedPcd }
if ($Missing.Count -gt 0) {
    Write-Error ("Missing field_sim map files:`n  - " + ($Missing -join "`n  - "))
    exit 2
}

# Check Docker image and container name (temporarily relax Stop so native stderr doesn't throw)
$prevEAP = $ErrorActionPreference
$ErrorActionPreference = "Continue"
& $Docker image inspect roscar-navigation-test 1>$null 2>$null
$imgExit = $LASTEXITCODE
& $Docker container inspect $Name 1>$null 2>$null
$cntExit = $LASTEXITCODE
$ErrorActionPreference = $prevEAP
if ($imgExit -ne 0) {
    throw "Missing Docker image 'roscar-navigation-test'. Build deploy/humble-test.Dockerfile and deploy/navigation-test.Dockerfile first."
}
if ($cntExit -eq 0) {
    throw "Container already running: $Name"
}

# Generate Webots world, procedural car PROTO/meshes, web3d.bin, and controller runtime.ini
$Out = Join-Path $Root "artifacts\field-sim"
& $Py -B (Join-Path $Root "scripts\field_sim\scene.py") --map $ResolvedMap
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$RunsDir = Join-Path $Out "runs"
New-Item -ItemType Directory -Force -Path $RunsDir | Out-Null
$RunId = (Get-Date -Format "yyyyMMdd-HHmmss") + $(if ($Name -ne "roscar-field") { "-$Name" } else { "" })
$FieldLog = Join-Path $RunsDir "$RunId.jsonl"
$NavLog = Join-Path $RunsDir "$RunId-navigation.log"

$DomainId = ($BridgePort % 90) + 10
$env:FIELD_LOG = $FieldLog
$env:FIELD_BRIDGE_PORT = "$BridgePort"
$env:FIELD_PORT = "$PagePort"
$env:WEBOTS_HOME = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $Webots)))

if ($Smoke) {
    # Anonymous build volume is removed automatically with this disposable container.
    $BuildMount = "/build"
    $SmokeFile = Join-Path $RunsDir "$RunId-smoke.json"
    $env:FIELD_SMOKE_RESULT = $SmokeFile
    $WebotsArgs = @("--minimize", "--no-rendering") + $WebotsArgs
} else {
    Remove-Item Env:FIELD_SMOKE_RESULT -ErrorAction SilentlyContinue
    $BuildMount = "${Name}-build:/build"
}

$DockerArgs = @(
    "run", "-d", "--rm", "--name", $Name,
    "-p", "127.0.0.1:${BridgePort}:${BridgePort}",
    "-e", "FIELD_BRIDGE_PORT=$BridgePort",
    "-e", "ROS_DOMAIN_ID=$DomainId"
)
foreach ($var in @("FIELD_SPEED", "FIELD_REVERSE", "FIELD_MAX_SPEED", "FIELD_MAX_REVERSE", "FIELD_MAX_TURN", "FIELD_REACTION", "FIELD_DECEL", "FIELD_CONFORMAL_CBF")) {
    $val = [Environment]::GetEnvironmentVariable($var)
    if ($val) { $DockerArgs += @("-e", "$var=$val") }
}
$DockerArgs += @(
    "-v", "${Root}:/workspace:ro",
    "-v", "${Out}:/field:ro",
    "-v", $BuildMount,
    "roscar-navigation-test",
    "bash", "/workspace/scripts/field_sim/start.sh"
)

$logProc = $null
$cid = $null
$webotsExit = 0
try {
    $cid = (& $Docker @DockerArgs).Trim()
    if ($LASTEXITCODE -ne 0 -or -not $cid) { throw "Failed to start container $Name" }
    Write-Host "Container started: $Name ($($cid.Substring(0, [math]::Min(12, $cid.Length))))"
    Write-Host "Web page: http://127.0.0.1:$PagePort/   log: $FieldLog"

    $logProc = Start-Process -FilePath $Docker -ArgumentList @("logs", "-f", $cid) `
        -RedirectStandardOutput $NavLog -RedirectStandardError ($NavLog + ".err") `
        -NoNewWindow -PassThru

    $ready = $false
    for ($i = 0; $i -lt 300; $i++) {
        $text = ""
        if (Test-Path $NavLog) { $text += (Get-Content $NavLog -Raw -ErrorAction SilentlyContinue) }
        if (Test-Path ($NavLog + ".err")) { $text += (Get-Content ($NavLog + ".err") -Raw -ErrorAction SilentlyContinue) }
        if ($text -match "Bridge waiting for Webots") {
            $ready = $true
            break
        }
        $prevEAP = $ErrorActionPreference
        $ErrorActionPreference = "Continue"
        & $Docker container inspect $cid 1>$null 2>$null
        $aliveExit = $LASTEXITCODE
        $ErrorActionPreference = $prevEAP
        if ($aliveExit -ne 0) {
            if (Test-Path $NavLog) { Get-Content $NavLog -Tail 30 | Write-Host }
            if (Test-Path ($NavLog + ".err")) { Get-Content ($NavLog + ".err") -Tail 30 | Write-Host }
            throw "Container $Name exited early. Check $NavLog"
        }
        Start-Sleep -Seconds 1
    }
    if (-not $ready) {
        if (Test-Path $NavLog) { Get-Content $NavLog -Tail 30 | Write-Host }
        if (Test-Path ($NavLog + ".err")) { Get-Content ($NavLog + ".err") -Tail 30 | Write-Host }
        throw "Timed out waiting for navigation bridge. Check $NavLog"
    }

    $WorldFile = Join-Path $Out "worlds\field.wbt"
    $wArgs = @("--batch", "--mode=realtime", "--stdout", "--stderr") + $WebotsArgs + @($WorldFile)
    & $Webots @wArgs
    $webotsExit = $LASTEXITCODE
}
finally {
    if ($logProc -and -not $logProc.HasExited) {
        Stop-Process -Id $logProc.Id -Force -ErrorAction SilentlyContinue
    }
    $ErrorActionPreference = "Continue"
    if ($cid) {
        & $Docker rm --force --volumes $cid 1>$null 2>$null
    } else {
        & $Docker rm --force --volumes $Name 1>$null 2>$null
    }
}

if ($Smoke) {
    if ($webotsExit -ne 0) {
        throw "Webots exited with code $webotsExit during smoke test"
    }
    if (-not (Test-Path $env:FIELD_SMOKE_RESULT) -or (Get-Item $env:FIELD_SMOKE_RESULT).Length -eq 0) {
        throw "Webots exited before the smoke trial wrote $env:FIELD_SMOKE_RESULT"
    }
    Get-Content $env:FIELD_SMOKE_RESULT
}
