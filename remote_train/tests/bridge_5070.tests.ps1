$ErrorActionPreference = "Stop"
. "$PSScriptRoot\..\scripts\bridge_5070.ps1"

function Assert-BridgeTest($ok, $name) {
    if (!$ok) { throw "FAIL: $name" }
    Write-Host "PASS $name"
}

$oldUrl = $env:ZZZ_URL
$oldIP = $env:ZZZ_TS_IP
try {
    $env:ZZZ_URL = $null
    $env:ZZZ_TS_IP = $null
    $ip = '100.101.102.103'
    $peer = [pscustomobject]@{ HostName='uzz-B760M-GAMING-X-WIFI6E-DDR4-GEN5'; OS='linux'; Online=$true; TailscaleIPs=@($ip,'fd7a::123') }
    $state = [pscustomobject]@{ BackendState='Running'; Peer=[pscustomobject]@{ node=$peer } }
    Assert-BridgeTest ((Select-TrainingPeer $state) -eq $ip) 'select known host and IPv4'
    $peer.Online=$false
    Assert-BridgeTest (!(Select-TrainingPeer $state)) 'reject offline'
    $peer.Online=$true
    $peer.HostName='other'
    Assert-BridgeTest (!(Select-TrainingPeer $state)) 'reject unrelated Linux node'
    $env:ZZZ_TS_IP=$ip
    Assert-BridgeTest ((Select-TrainingPeer $state) -eq $ip) 'explicit online IP'
    $state.BackendState='NeedsLogin'
    Assert-BridgeTest (!(Select-TrainingPeer $state)) 'reject logged out'
    function Test-BridgeListener($Port) { return $Port -in $listening }
    $listening=@()
    $opts=Get-BridgeOptions $ip
    Assert-BridgeTest ($opts -contains '127.0.0.1:2222:127.0.0.1:22' -and $opts -contains '127.0.0.1:8765:127.0.0.1:8765') 'loopback forwards'
    $listening=@(2222)
    Assert-BridgeTest ((Get-BridgeOptions $ip) -notcontains '127.0.0.1:2222:127.0.0.1:22') 'preserve existing SSH listener'
    function Get-TrainingPeer { return $ip }
    function Test-TrainingHealth { return $healthy }
    function Start-TrainingForward($TailIP) {
        if ($TailIP) { $script:attempts+='T'; return $tsOK }
        $script:attempts+='G'; return $true
    }
    $script:attempts=''
    $tsOK=$true
    Connect-TrainingBridge
    Assert-BridgeTest ($script:attempts -eq 'T') 'prefer Tailscale'
    $tsOK=$false
    $script:attempts=''
    Connect-TrainingBridge
    Assert-BridgeTest ($script:attempts -eq 'TG') 'SSH fallback'
    $listening=@(8765)
    $script:attempts=''
    $healthy=$true
    Connect-TrainingBridge
    Assert-BridgeTest (!$script:attempts) 'reuse existing healthy mapping'
    $healthy=$false
    $rejected=$false
    try { Connect-TrainingBridge } catch { $rejected=$_.Exception.Message -like '8765*' }
    Assert-BridgeTest ($rejected -and !$script:attempts) 'leave conflicting mapping intact'
    $env:ZZZ_URL='http://127.0.0.1:18765'
    Connect-TrainingBridge
    Assert-BridgeTest (!$script:attempts) 'explicit CLI URL'
} finally {
    $env:ZZZ_URL=$oldUrl
    $env:ZZZ_TS_IP=$oldIP
}
