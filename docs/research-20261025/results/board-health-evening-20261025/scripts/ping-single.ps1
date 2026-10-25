[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string]$Target,
    [string]$OutFile
)

$ErrorActionPreference = 'Stop'

$text = "target=$Target`n"
$text += "started_utc=$((Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffZ'))`n"
try {
    $reply = Test-Connection -TargetName $Target -Count 1 -ErrorAction Stop
    $text += ($reply | Format-List -Property Source, Address, Status, Latency, BufferSize | Out-String -Width 300)
    $text += ("received={0}`n" -f @($reply).Count)
}
catch {
    $text += "error=$($_.Exception.GetType().FullName): $($_.Exception.Message)`n"
    $text += "received=0`n"
}
$text += "finished_utc=$((Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffZ'))"

if ($OutFile) { $text | Out-File -LiteralPath $OutFile -Encoding utf8 }
$text
