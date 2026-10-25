<#
 * @file wsl-capture.ps1
 * @brief 以参数数组启动原生进程并把 stdout/stderr 按原始字节写盘，返回退出码。
 * @note 不使用 shell 拼接与管道；调用方负责在非零退出码时停止。
 #>

function Invoke-NativeCaptured {
    param(
        [Parameter(Mandatory = $true)][string]$FileName,
        [Parameter(Mandatory = $true)][string[]]$Arguments,
        [Parameter(Mandatory = $true)][string]$StdOutPath,
        [Parameter(Mandatory = $true)][string]$StdErrPath
    )
    $psi = [System.Diagnostics.ProcessStartInfo]::new()
    $psi.FileName = $FileName
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $true
    foreach ($argument in $Arguments) { $psi.ArgumentList.Add($argument) }
    $process = [System.Diagnostics.Process]::new()
    $process.StartInfo = $psi
    $stdout = [System.IO.File]::Create($StdOutPath)
    $stderr = [System.IO.File]::Create($StdErrPath)
    try {
        if (-not $process.Start()) { throw "failed to start $FileName" }
        $stdoutCopy = $process.StandardOutput.BaseStream.CopyToAsync($stdout)
        $stderrCopy = $process.StandardError.BaseStream.CopyToAsync($stderr)
        $process.WaitForExit()
        $null = $stdoutCopy.GetAwaiter().GetResult()
        $null = $stderrCopy.GetAwaiter().GetResult()
        return $process.ExitCode
    }
    finally {
        $stdout.Dispose()
        $stderr.Dispose()
        $process.Dispose()
    }
}

function Invoke-WslCaptured {
    param(
        [Parameter(Mandatory = $true)][string[]]$Arguments,
        [Parameter(Mandatory = $true)][string]$StdOutPath,
        [Parameter(Mandatory = $true)][string]$StdErrPath
    )
    return Invoke-NativeCaptured -FileName 'wsl.exe' -Arguments (@('-d', 'Ubuntu-22.04', '--exec') + $Arguments) -StdOutPath $StdOutPath -StdErrPath $StdErrPath
}

function ConvertTo-WslPath {
    param([Parameter(Mandatory = $true)][string]$Path)
    $full = [System.IO.Path]::GetFullPath($Path)
    $root = [System.IO.Path]::GetPathRoot($full)
    if ($root.Length -lt 2 -or $root[1] -ne ':') { throw "unsupported path root: $root" }
    $drive = [char]::ToLowerInvariant($root[0])
    $rest = $full.Substring($root.Length).Replace('\', '/')
    return "/mnt/$drive/$rest"
}
