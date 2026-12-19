[CmdletBinding()]
param(
    [string]$Target = '10.132.85.1',
    [int]$Port = 22,
    [int]$TimeoutMs = 3000,
    [Parameter(Mandatory = $true)][string]$OutFile
)

$ErrorActionPreference = 'Stop'

function Format-SocketException {
    param([System.Exception]$Exception)
    if ($null -eq $Exception) { return $null }
    $inner = $Exception
    while ($inner.InnerException) { $inner = $inner.InnerException }
    return ('{0}: {1} | inner {2}: {3}' -f $Exception.GetType().FullName, $Exception.Message, $inner.GetType().FullName, $inner.Message)
}

$sw = [System.Diagnostics.Stopwatch]::StartNew()
$record = [ordered]@{
    target        = $Target
    port          = $Port
    timeout_ms    = $TimeoutMs
    started_utc   = (Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffZ')
    connect       = $null
    connect_task  = $null
    read          = $null
    read_task     = $null
    bytes         = $null
    banner        = $null
    error         = $null
    elapsed_ms    = $null
    finished_utc  = $null
}

$client = $null
try {
    $client = [System.Net.Sockets.TcpClient]::new()
    $connectTask = $client.ConnectAsync($Target, $Port)
    $record.connect_task = $connectTask.GetType().FullName

    if (-not $connectTask.Wait($TimeoutMs)) {
        $record.connect = 'timeout'
    }
    elseif ($connectTask.IsFaulted) {
        $record.connect = 'faulted'
        $record.error = Format-SocketException $connectTask.Exception
    }
    else {
        $record.connect = 'ok'
        $stream = $client.GetStream()
        $buffer = [byte[]]::new(512)
        $readTask = $stream.ReadAsync($buffer, 0, $buffer.Length)
        $record.read_task = $readTask.GetType().FullName

        if (-not $readTask.Wait($TimeoutMs)) {
            $record.read = 'timeout'
        }
        elseif ($readTask.IsFaulted) {
            $record.read = 'faulted'
            $record.error = Format-SocketException $readTask.Exception
        }
        else {
            $count = $readTask.Result
            $record.bytes = $count
            if ($count -eq 0) {
                $record.read = 'eof'
            }
            else {
                $record.read = 'data'
                $record.banner = [System.Text.Encoding]::ASCII.GetString($buffer, 0, $count)
            }
        }
    }
}
catch {
    if (-not $record.connect) { $record.connect = 'exception' }
    $record.error = Format-SocketException $_.Exception
}
finally {
    if ($client) { $client.Dispose() }
    $sw.Stop()
    $record.elapsed_ms = $sw.ElapsedMilliseconds
    $record.finished_utc = (Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffZ')
}

$json = $record | ConvertTo-Json -Depth 4
$json | Out-File -LiteralPath $OutFile -Encoding utf8
$json
