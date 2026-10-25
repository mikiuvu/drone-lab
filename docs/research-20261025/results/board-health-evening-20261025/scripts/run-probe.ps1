[CmdletBinding()]
param(
    [string]$Root = 'D:\Robomaster code\drone',
    [int]$TimeoutMs = 5000
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Root 'work\board-health-evening-20261025'
New-Item -ItemType Directory -Force -Path $work | Out-Null

function Write-Evidence {
    param([string]$Name, [string]$Text)
    $path = Join-Path $work $Name
    $Text | Out-File -LiteralPath $path -Encoding utf8
    Write-Host ("wrote {0} ({1} bytes)" -f $Name, (Get-Item -LiteralPath $path).Length)
}

$targets = @(
    [ordered]@{ address = '10.132.85.1'; ifindex = 17; transport = 'CDC NCM'; ping = '20-ping-10.132.85.1.txt'; tcp = '21-tcp22-10.132.85.1-attempt1.json' },
    [ordered]@{ address = '10.132.86.1'; ifindex = 6; transport = 'RNDIS'; ping = '22-ping-10.132.86.1.txt'; tcp = '23-tcp22-10.132.86.1-attempt1.json' }
)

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

& (Join-Path $work 'adapter-pnp-chain.ps1') -IfIndex 6, 17 -OutFile (Join-Path $work '10-adapter-pnp-chain.txt') | Out-Null
if ($LASTEXITCODE -ne 0 -and $null -ne $LASTEXITCODE) { throw "adapter-pnp-chain.ps1 failed with exit $LASTEXITCODE" }
Write-Host ("wrote 10-adapter-pnp-chain.txt ({0} bytes)" -f (Get-Item -LiteralPath (Join-Path $work '10-adapter-pnp-chain.txt')).Length)

foreach ($target in $targets) {
    $address = $target.address
    Write-Host ("--- {0} ({1}, ifIndex {2}) ---" -f $address, $target.transport, $target.ifindex)

    & (Join-Path $work 'ping-single.ps1') -Target $address -OutFile (Join-Path $work $target.ping) | Out-Null
    Write-Host ("wrote {0}" -f $target.ping)

    & (Join-Path $work 'tcp22-banner.ps1') -Target $address -Port 22 -TimeoutMs $TimeoutMs -OutFile (Join-Path $work $target.tcp) | Out-Null
    Write-Host ("wrote {0}" -f $target.tcp)
}

$neighborAfter = Get-NetNeighbor -AddressFamily IPv4 -ErrorAction SilentlyContinue |
    Where-Object { $_.IPAddress -in @('10.132.85.1', '10.132.86.1') } |
    Sort-Object InterfaceIndex |
    Format-Table -AutoSize ifIndex, IPAddress, LinkLayerAddress, State, InterfaceAlias |
    Out-String -Width 300
Write-Evidence '30-net-neighbor-post.txt' $neighborAfter

Write-Host 'board-health-evening probe phase complete'
