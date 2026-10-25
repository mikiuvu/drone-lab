[CmdletBinding()]
param(
    [int[]]$IfIndex = @(6, 17),
    [string]$OutFile
)

$ErrorActionPreference = 'Stop'

function Get-DevProp {
    param([string]$InstanceId, [string]$Key)
    try {
        (Get-PnpDeviceProperty -InstanceId $InstanceId -KeyName $Key -ErrorAction Stop).Data
    }
    catch {
        $null
    }
}

$lines = [System.Collections.Generic.List[string]]::new()

foreach ($idx in $IfIndex) {
    $adapter = Get-NetAdapter -InterfaceIndex $idx
    $lines.Add("=== interface ifIndex=$idx ===")
    $lines.Add("name=$($adapter.Name)")
    $lines.Add("description=$($adapter.InterfaceDescription)")
    $lines.Add("status=$($adapter.Status) linkSpeed=$($adapter.LinkSpeed) mac=$($adapter.MacAddress)")
    $lines.Add("pnpDeviceId=$($adapter.PnpDeviceID)")
    $lines.Add("driver=$($adapter.DriverDescription) version=$($adapter.DriverVersion)")

    $node = $adapter.PnpDeviceID
    $depth = 0
    while ($node -and $depth -lt 8) {
        $dev = Get-PnpDevice -InstanceId $node -ErrorAction SilentlyContinue
        $lines.Add("  [$depth] instanceId=$node")
        if ($dev) {
            $lines.Add("      class=$($dev.Class) status=$($dev.Status) friendly=$($dev.FriendlyName)")
        }
        $desc = Get-DevProp $node 'DEVPKEY_Device_BusReportedDeviceDesc'
        if ($desc) { $lines.Add("      busReportedDesc=$desc") }
        $hids = Get-DevProp $node 'DEVPKEY_Device_HardwareIds'
        if ($hids) { $lines.Add("      hardwareIds=" + ($hids -join ' | ')) }
        $parent = Get-DevProp $node 'DEVPKEY_Device_Parent'
        $node = $parent
        $depth++
    }
    $lines.Add('')
}

$text = $lines -join "`n"
if ($OutFile) { $text | Out-File -LiteralPath $OutFile -Encoding utf8 }
$text
