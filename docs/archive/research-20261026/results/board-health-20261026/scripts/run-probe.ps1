[CmdletBinding()]
param(
    [string]$Root = 'D:\Robomaster code\drone',
    [int]$TimeoutMs = 5000
)

$ErrorActionPreference = 'Stop'
if (Get-Variable -Name PSNativeCommandUseErrorActionPreference -ErrorAction SilentlyContinue) {
    $PSNativeCommandUseErrorActionPreference = $false
}

$work = Join-Path $Root 'work\board-health-20261026'
New-Item -ItemType Directory -Force -Path $work | Out-Null

$pwsh = (Get-Command pwsh).Source

# 接入身份锚点：Nano 复合设备父实例（USB 359f:2120，序列号 e5c9de991519c372）。
$usbSerial = 'e5c9de991519c372'
$compositeParent = 'USB\VID_359F&PID_2120\' + $usbSerial

function Write-Evidence {
    param([string]$Name, [string]$Text)
    $path = Join-Path $work $Name
    $Text | Out-File -LiteralPath $path -Encoding utf8
    Write-Host ("wrote {0} ({1} bytes)" -f $Name, (Get-Item -LiteralPath $path).Length)
}

function Get-DevProp {
    param([string]$InstanceId, [string]$Key)
    try { (Get-PnpDeviceProperty -InstanceId $InstanceId -KeyName $Key -ErrorAction Stop).Data } catch { $null }
}

function Get-FirstHostAddress {
    param([string]$Address, [int]$PrefixLength)
    $bytes = [System.Net.IPAddress]::Parse($Address).GetAddressBytes()
    [array]::Reverse($bytes)
    $value = [System.BitConverter]::ToUInt32($bytes, 0)
    $mask = if ($PrefixLength -le 0) { [uint32]0 } elseif ($PrefixLength -ge 32) { [uint32]::MaxValue } else { [uint32]([uint32]::MaxValue -shl (32 - $PrefixLength)) }
    $network = $value -band $mask
    $firstHost = $network + 1
    $out = [System.BitConverter]::GetBytes([uint32]$firstHost)
    [array]::Reverse($out)
    ([System.Net.IPAddress]::new($out)).ToString()
}

# 每个子脚本以独立 pwsh 进程运行，记录真实退出码。
$exitCodes = [System.Collections.Generic.List[object]]::new()
function Invoke-Child {
    param([string]$Label, [string]$ScriptPath, [string[]]$ScriptArgs)
    $logPath = Join-Path $work ($Label + '.stdout.txt')
    $cmdArgs = @('-NoProfile', '-File', $ScriptPath) + $ScriptArgs
    & $pwsh @cmdArgs *> $logPath
    $code = $LASTEXITCODE
    $exitCodes.Add([ordered]@{
        label  = $Label
        script = Split-Path -Leaf $ScriptPath
        args   = ($ScriptArgs -join ' ')
        exit   = $code
    })
    Write-Host ("{0}: exit={1}" -f $Label, $code)
    $code
}

$now = Get-Date
$tz = Get-TimeZone
$hostTime = @(
    'utc=' + $now.ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffZ')
    'local=' + $now.ToString('yyyy-MM-ddTHH:mm:ss.fff')
    'timezone_id=' + $tz.Id
    'timezone_display=' + $tz.DisplayName
    'utc_offset=' + $tz.BaseUtcOffset.ToString()
) -join "`n"
Write-Evidence '00-host-time.txt' $hostTime

$adapters = Get-NetAdapter | Sort-Object ifIndex |
    Format-List ifIndex, Name, InterfaceDescription, Status, LinkSpeed, MacAddress, MediaConnectionState, PnpDeviceID |
    Out-String -Width 300
Write-Evidence '01-net-adapters.txt' $adapters

$ipv4 = Get-NetIPAddress -AddressFamily IPv4 |
    Sort-Object InterfaceIndex, IPAddress |
    Format-Table -AutoSize InterfaceIndex, InterfaceAlias, IPAddress, PrefixLength, AddressState, PrefixOrigin |
    Out-String -Width 300
Write-Evidence '02-net-ipv4.txt' $ipv4

$neighborBefore = Get-NetNeighbor -AddressFamily IPv4 -ErrorAction SilentlyContinue |
    Sort-Object InterfaceIndex, IPAddress |
    Format-Table -AutoSize ifIndex, IPAddress, LinkLayerAddress, State, InterfaceAlias |
    Out-String -Width 300
Write-Evidence '03-net-neighbor.txt' $neighborBefore

# 动态发现 Nano 接口：父链必须命中复合设备实例。
$targets = [System.Collections.Generic.List[object]]::new()
foreach ($a in (Get-NetAdapter | Sort-Object ifIndex)) {
    $node = $a.PnpDeviceID
    $depth = 0
    $matched = $false
    while ($node -and $depth -lt 8) {
        if ($node -eq $compositeParent) { $matched = $true; break }
        $node = Get-DevProp $node 'DEVPKEY_Device_Parent'
        $depth++
    }
    if (-not $matched) { continue }

    $busDesc = Get-DevProp $a.PnpDeviceID 'DEVPKEY_Device_BusReportedDeviceDesc'
    $ip = Get-NetIPAddress -InterfaceIndex $a.ifIndex -AddressFamily IPv4 -ErrorAction SilentlyContinue |
        Where-Object { $_.AddressState -eq 'Preferred' -and $_.IPAddress -notlike '169.254.*' } |
        Sort-Object IPAddress | Select-Object -First 1
    if (-not $ip) { continue }

    $targets.Add([ordered]@{
        transport     = $busDesc
        ifindex       = $a.ifIndex
        alias         = $a.Name
        instance_id   = $a.PnpDeviceID
        host_address  = ('{0}/{1}' -f $ip.IPAddress, $ip.PrefixLength)
        board_address = (Get-FirstHostAddress -Address $ip.IPAddress -PrefixLength $ip.PrefixLength)
    })
}

if ($targets.Count -eq 0) { throw "no Nano interface found under $compositeParent" }
$targets = @($targets | Sort-Object { $_.transport })

$discovery = (@($targets | ForEach-Object {
    "transport=$($_.transport) ifindex=$($_.ifindex) alias=$($_.alias) host=$($_.host_address) board=$($_.board_address)"
    "  instance_id=$($_.instance_id)"
})) -join "`n"
Write-Evidence '05-nano-discovery.txt' $discovery

# adapter-pnp-chain.ps1 的 -IfIndex 是 [int[]]；经子进程 -File 传参无法表达数组字面量，
# 因此按接口逐个调用，再按 ifIndex 升序合并为单个证据文件。
$ifIndexes = @($targets | ForEach-Object { $_.ifindex } | Sort-Object)
$pnpParts = [System.Collections.Generic.List[string]]::new()
foreach ($idx in $ifIndexes) {
    $part = Join-Path $work ("10-adapter-pnp-chain-ifIndex{0}.part.txt" -f $idx)
    Invoke-Child ("10-adapter-pnp-chain-ifIndex$idx") (Join-Path $work 'adapter-pnp-chain.ps1') @(
        '-IfIndex', $idx.ToString(),
        '-OutFile', $part
    ) | Out-Null
    $pnpParts.Add($part)
}
$pnpText = (@($pnpParts | ForEach-Object { Get-Content -LiteralPath $_ -Raw -Encoding utf8 })) -join ''
$pnpPath = Join-Path $work '10-adapter-pnp-chain.txt'
$pnpText | Out-File -LiteralPath $pnpPath -Encoding utf8
Write-Host ("wrote 10-adapter-pnp-chain.txt ({0} bytes)" -f (Get-Item -LiteralPath $pnpPath).Length)

$index = 1
foreach ($target in $targets) {
    $address = $target.board_address
    $pingName = '{0}-ping-{1}.txt' -f (20 + (($index - 1) * 2)), $address
    $tcpName = '{0}-tcp22-{1}-attempt1.json' -f (21 + (($index - 1) * 2)), $address
    Write-Host ("--- {0} ({1}, ifIndex {2}) ---" -f $address, $target.transport, $target.ifindex)

    Invoke-Child ("20-ping-$address") (Join-Path $work 'ping-single.ps1') @(
        '-Target', $address,
        '-OutFile', (Join-Path $work $pingName)
    ) | Out-Null

    Invoke-Child ("21-tcp22-$address") (Join-Path $work 'tcp22-banner.ps1') @(
        '-Target', $address,
        '-Port', '22',
        '-TimeoutMs', $TimeoutMs.ToString(),
        '-OutFile', (Join-Path $work $tcpName)
    ) | Out-Null

    $index++
}

$neighborAfter = Get-NetNeighbor -AddressFamily IPv4 -ErrorAction SilentlyContinue |
    Where-Object { $_.IPAddress -in @($targets.board_address) } |
    Sort-Object InterfaceIndex |
    Format-Table -AutoSize ifIndex, IPAddress, LinkLayerAddress, State, InterfaceAlias |
    Out-String -Width 300
Write-Evidence '30-net-neighbor-post.txt' $neighborAfter

$exitText = (@($exitCodes | ForEach-Object {
    "label=$($_.label) script=$($_.script) args=[$($_.args)] exit=$($_.exit)"
})) -join "`n"
Write-Evidence '40-exit-codes.txt' $exitText

$bad = @($exitCodes | Where-Object { $_.exit -ne 0 })
if ($bad.Count -gt 0) { throw ("child scripts exited non-zero: " + (($bad | ForEach-Object { $_.label }) -join ', ')) }

Write-Host 'board-health-20261026 probe phase complete'
