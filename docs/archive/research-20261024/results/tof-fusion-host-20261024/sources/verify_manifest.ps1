$ErrorActionPreference = 'Stop'

# 逐项核对 manifest.json 的 archived_files：路径、字节数与 SHA-256 必须一致。
$archiveRoot = Split-Path -Parent $PSScriptRoot
$manifestPath = Join-Path $archiveRoot 'manifest.json'
$manifest = Get-Content -LiteralPath $manifestPath -Encoding UTF8 -Raw | ConvertFrom-Json

$failures = @()
foreach ($entry in $manifest.archived_files) {
  $full = Join-Path $archiveRoot $entry.path
  if (-not (Test-Path -LiteralPath $full)) {
    $failures += "missing: $($entry.path)"
    continue
  }
  $item = Get-Item -LiteralPath $full
  $sha = (Get-FileHash -LiteralPath $full -Algorithm SHA256).Hash.ToLower()
  if ($item.Length -ne $entry.bytes) {
    $failures += "size mismatch: $($entry.path) $($item.Length) != $($entry.bytes)"
  }
  if ($sha -ne $entry.sha256) {
    $failures += "sha256 mismatch: $($entry.path) $sha != $($entry.sha256)"
  }
}

if ($failures.Count -ne 0) {
  $failures | ForEach-Object { Write-Output $_ }
  throw "manifest verification failed: $($failures.Count) of $($manifest.archived_files.Count)"
}
Write-Output "manifest verified: $($manifest.archived_files.Count) files"
