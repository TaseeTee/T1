param([ValidateSet('1.0','2.0')][string]$Width = '1.0')
$ErrorActionPreference = 'Stop'
$tag = '5ht2a-go1:t5-v7'
$sim = 'registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0'
$repo = Join-Path $env:USERPROFILE 'Downloads\go1-simulator-public'
function Check-Exit($step) { if ($LASTEXITCODE -ne 0) { throw "$step failed (exit $LASTEXITCODE)" } }
if (!(Test-Path (Join-Path $repo 'run_local.py'))) { throw 'Public simulator repository not found in Downloads.' }
docker info --format '{{.OSType}}'; Check-Exit 'Docker Engine'
wsl -d Ubuntu -- docker info --format '{{.OSType}}'; Check-Exit 'WSL Docker integration'
Push-Location $PSScriptRoot
try {
    docker build --platform linux/amd64 -t $tag .; Check-Exit 'Build'
    python verify.py $tag; Check-Exit 'Verify'
    docker image inspect $sim *> $null
    if ($LASTEXITCODE -ne 0) { docker pull $sim; Check-Exit 'Simulator pull' }
} finally { Pop-Location }
wsl -d Ubuntu --cd "$repo" -- python3 run_local.py --task T5 --headless --logs --course-width $Width --participant-image $tag --sim-image $sim
Check-Exit 'Local run'
