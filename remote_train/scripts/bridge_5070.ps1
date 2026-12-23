# Windows PowerShell 5.1. Shared by console and training scripts.
function Select-TrainingPeer($State) {
    if ($State.BackendState -ne 'Running') { return }
    $names = @('uzz-B760M-GAMING-X-WIFI6E-DDR4-GEN5','ZZZ-RTX5070')
    foreach ($entry in $State.Peer.PSObject.Properties) {
        $peer = $entry.Value
        if (!$peer.Online -or $peer.OS -ne 'linux') { continue }
        foreach ($ip in $peer.TailscaleIPs) {
            if ($ip -notmatch '^100\.(6[4-9]|[7-9][0-9]|1[01][0-9]|12[0-7])\.\d{1,3}\.\d{1,3}$' -or
                !($ip -as [ipaddress])) { continue }
            if ($env:ZZZ_TS_IP) {
                if ($env:ZZZ_TS_IP -eq $ip) { $ip }
            } elseif ($peer.HostName -in $names -or ($peer.DNSName -split '\.')[0] -in $names) { $ip }
        }
    }
}

function Get-TrainingPeer {
    $exe = Get-Command tailscale.exe -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty Source
    if (!$exe) { $exe = Join-Path $env:ProgramFiles 'Tailscale\tailscale.exe' }
    if (!(Test-Path -LiteralPath $exe)) { Write-Host '[Tailscale] Windows 未安装客户端。'; return }
    try {
        $state = (& $exe status --json 2>$null | Out-String) | ConvertFrom-Json
        $addresses = @(Select-TrainingPeer $state)
        if ($addresses.Count -eq 1) { return $addresses[0] }
        Write-Host "[Tailscale] 状态 $($state.BackendState)，未找到唯一在线的 5070。检查登录或设置 ZZZ_TS_IP。"
    } catch { Write-Host "[Tailscale] 无法读取状态。$($_.Exception.Message)" }
}

function Test-TrainingHealth {
    try {
        $info = Invoke-RestMethod -Uri 'http://127.0.0.1:8765/api/health' -TimeoutSec 5 -MaximumRedirection 0 -ErrorAction Stop
        return ($info.ok -eq $true -and $info.node_name -eq 'ZZZ-RTX5070')
    } catch { return $false }
}

function Test-BridgeListener([int]$Port) {
    $active = [Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveTcpListeners()
    return [bool]($active | Where-Object { $_.Port -eq $Port -and $_.Address.ToString() -in @('127.0.0.1','0.0.0.0','::') })
}

function Get-BridgeOptions([string]$TailIP) {
    $options = @('-n','-N','-T','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
        '-o','HostKeyAlias=zzz-5070ti','-o','ExitOnForwardFailure=yes','-o','ConnectTimeout=8',
        '-o','ServerAliveInterval=15','-o','ServerAliveCountMax=3','-L','127.0.0.1:8765:127.0.0.1:8765')
    if ($TailIP) {
        $options += @('-o',"HostName=$TailIP",'-p','22')
        if (!(Test-BridgeListener 2222)) {
            $options += @('-L','127.0.0.1:2222:127.0.0.1:22')
        }
    }
    $options + 'zzz-5070ti'
}

function Start-TrainingForward([string]$TailIP) {
    $channel = if ($TailIP) { 'Tailscale SSH' } else { 'Gullix SSH' }
    $options = Get-BridgeOptions $TailIP
    $proc = Start-Process -FilePath 'ssh.exe' -ArgumentList $options -WindowStyle Hidden -PassThru
    $ready = $false
    try {
        $until = [DateTime]::UtcNow.AddSeconds(18)
        while (!$proc.HasExited -and [DateTime]::UtcNow -lt $until) {
            if ((Test-BridgeListener 8765) -and (Test-TrainingHealth) -and !$proc.HasExited) {
                $ready = $true
                Write-Host "[OK] $channel 已连接 ZZZ-RTX5070，隧道 PID=$($proc.Id)。" -ForegroundColor Green
                return $true
            }
            Start-Sleep -Milliseconds 450
        }
        Write-Host "[WARN] $channel 未通过检查。请核对主机密钥、sshd 监听和 zzz 服务。"
        return $false
    } finally {
        # Only clean up this attempt's own child, never an existing listener.
        if (!$ready -and !$proc.HasExited) {
            Stop-Process -InputObject $proc -ErrorAction SilentlyContinue
            $proc.WaitForExit(3000) | Out-Null
        }
        $proc.Dispose()
    }
}

function Connect-TrainingBridge {
    if ($env:ZZZ_URL -and $env:ZZZ_URL.TrimEnd('/') -ne 'http://127.0.0.1:8765') {
        Write-Host '[INFO] 使用显式指定的 ZZZ_URL，跳过默认端口管理。'
        return
    }
    if (Test-BridgeListener 8765) {
        if (Test-TrainingHealth) { Write-Host '[OK] 复用 127.0.0.1:8765 上的 ZZZ-RTX5070。'; return }
        throw '8765 已被占用且节点验证失败。请检查原映射，未停止任何进程。'
    }
    $ip = Get-TrainingPeer
    if ($ip -and (Start-TrainingForward $ip)) { return }
    if (!(Test-BridgeListener 8765) -and (Test-BridgeListener 2222) -and (Start-TrainingForward)) { return }
    if (Test-TrainingHealth) { return }
    throw '无法连接 5070。请确认 Tailscale 两端在线，或在 Gullix 打开 2222/8765 映射。'
}
