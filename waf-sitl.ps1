$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$env:PYTHONUTF8 = '1'
$env:WAFDIR = Join-Path $repoRoot 'modules\waf\waf3-2.0.27-7466488a210ab2b8a7c4c6785786b931'

if ($args.Count -eq 0) {
    python (Join-Path $repoRoot 'waf') configure --board sitl --disable-gccdeps --disable-DroneCAN --disable-CAN-Logging --disable-networking
} else {
    python (Join-Path $repoRoot 'waf') @args
}
