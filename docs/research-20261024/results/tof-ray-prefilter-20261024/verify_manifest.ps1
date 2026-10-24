param(
  [string]$Arc = 'D:\Robomaster code\drone\docs\research-20261024\results\tof-ray-prefilter-20261024',
  [string]$Repo = 'D:\Robomaster code\drone'
)
$ErrorActionPreference = 'Stop'

# 按 manifest.json 核对归档字节数与 SHA-256；输入文件存在时一并核对。
$manifest = Get-Content -LiteralPath (Join-Path $Arc 'manifest.json') -Encoding UTF8 -Raw | ConvertFrom-Json
$problems = [System.Collections.Generic.List[string]]::new()

foreach ($entry in $manifest.archived_files) {
  $path = Join-Path $Arc ($entry.file -replace '/', '\')
  if (-not (Test-Path -LiteralPath $path)) { $problems.Add("missing: $($entry.file)"); continue }
  $item = Get-Item -LiteralPath $path
  $hash = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLower()
  if ($item.Length -ne $entry.bytes) { $problems.Add("bytes mismatch: $($entry.file) $($item.Length) != $($entry.bytes)") }
  if ($hash -ne $entry.sha256) { $problems.Add("sha256 mismatch: $($entry.file) $hash != $($entry.sha256)") }
}

foreach ($name in $manifest.inputs.PSObject.Properties.Name) {
  $input = $manifest.inputs.$name
  if (-not (Test-Path -LiteralPath $input.path)) { Write-Output "input not present (skipped): $name"; continue }
  $item = Get-Item -LiteralPath $input.path
  $hash = (Get-FileHash -LiteralPath $input.path -Algorithm SHA256).Hash.ToLower()
  if ($item.Length -ne $input.bytes) { $problems.Add("input bytes mismatch: $name") }
  if ($hash -ne $input.sha256) { $problems.Add("input sha256 mismatch: $name") }
}

foreach ($name in $manifest.repo_sources.PSObject.Properties.Name) {
  $source = $manifest.repo_sources.$name
  $path = Join-Path $Repo $source.path.Substring($Repo.Length + 1)
  if (-not (Test-Path -LiteralPath $path)) { Write-Output "repo source not present (skipped): $name"; continue }
  $hash = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLower()
  if ($hash -ne $source.sha256) { $problems.Add("repo source sha256 mismatch: $name") }
}

if ($problems.Count -gt 0) {
  $problems | ForEach-Object { Write-Output $_ }
  throw "manifest verification failed: $($problems.Count) problem(s)"
}
Write-Output "manifest verified: $($manifest.archived_files.Count) archived files"
