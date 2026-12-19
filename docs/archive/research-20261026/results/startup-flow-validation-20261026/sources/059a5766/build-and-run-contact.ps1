[CmdletBinding()]
param(
    [string]$Root = 'D:\Robomaster code\drone',
    [string]$Distro = 'Ubuntu-22.04'
)

# pwsh 直接调用 wsl --exec，参数数组；编译与运行分别检查原生退出码，不经 bash/tee。
$ErrorActionPreference = 'Stop'
if (Get-Variable -Name PSNativeCommandUseErrorActionPreference -ErrorAction SilentlyContinue) {
    $PSNativeCommandUseErrorActionPreference = $false
}

$rel = 'work/uwb-free-validation-20261026/flow-review'
$wslRoot = '/mnt/' + $Root.Substring(0, 1).ToLower() + ($Root.Substring(2) -replace '\\', '/')
$dir = "$wslRoot/$rel"
$winDir = Join-Path $Root ($rel -replace '/', '\')

$compile = @('-d', $Distro, '--exec', '/usr/bin/g++', '-std=c++17', '-O2',
    '-I', "$wslRoot/simulation/companion/include", '-I', '/usr/include/eigen3',
    "$dir/flow_contact_probe.cpp", "$dir/build/libcompanion_core.a", '-o', "$dir/flow_contact_probe")
& wsl @compile 1> (Join-Path $winDir 'contact-compile.stdout.txt') 2> (Join-Path $winDir 'contact-compile.stderr.txt')
$compileExit = $LASTEXITCODE
Write-Host "contact-compile: exit=$compileExit"

$runArgs = @('-d', $Distro, '--exec', "$dir/flow_contact_probe", "$dir/contact-result.json")
& wsl @runArgs 1> (Join-Path $winDir 'contact-run.stdout.txt') 2> (Join-Path $winDir 'contact-run.stderr.txt')
$runExit = $LASTEXITCODE
Write-Host "contact-run: exit=$runExit"

if ($compileExit -ne 0) { throw "contact probe compile failed: exit=$compileExit" }
if ($runExit -ne 0) { throw "contact probe run failed: exit=$runExit" }
Write-Host 'contact probe complete'
