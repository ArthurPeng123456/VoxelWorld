param(
    [Parameter(Mandatory=$true)][string]$Executable,
    [string[]]$Arguments = @(),
    [int]$MemoryLimitMiB = 8192,
    [int]$MinimumFreeMiB = 8192,
    [int]$TimeoutSeconds = 240,
    [string]$Log = 'tmp/process-guard.csv'
)
$ErrorActionPreference = 'Stop'
$executablePath = (Resolve-Path -LiteralPath $Executable).Path
$logPath = [IO.Path]::GetFullPath((Join-Path (Get-Location) $Log))
[IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($logPath)) | Out-Null
$launch = [Diagnostics.ProcessStartInfo]::new()
$launch.FileName = $executablePath
$launch.WorkingDirectory = (Get-Location).Path
$launch.UseShellExecute = $false
$launch.CreateNoWindow = $true
$launch.WindowStyle = [Diagnostics.ProcessWindowStyle]::Hidden
$launch.RedirectStandardOutput = $true
$launch.RedirectStandardError = $true
if ($launch.PSObject.Properties['ArgumentList']) {
    foreach ($argument in $Arguments) { $launch.ArgumentList.Add($argument) }
} else {
    # Windows PowerShell 5.1 uses the CRT command-line quoting convention.
    $launch.Arguments = ($Arguments | ForEach-Object {
        $escaped = [regex]::Replace($_, '(\\*)"', '$1$1\"')
        '"' + [regex]::Replace($escaped, '(\\+)$', '$1$1') + '"'
    }) -join ' '
}
$child = [Diagnostics.Process]::Start($launch)
$outputTask = $child.StandardOutput.ReadToEndAsync()
$errorTask = $child.StandardError.ReadToEndAsync()
$watch = [Diagnostics.Stopwatch]::StartNew()
$logFile = [IO.StreamWriter]::new($logPath)
$reason = $null
try {
    $logFile.WriteLine('elapsed_s,pid,private_mib,working_set_mib,free_physical_mib,free_commit_mib')
    while (-not $child.HasExited) {
        $child.Refresh()
        $os = Get-CimInstance Win32_OperatingSystem
        $private = $child.PrivateMemorySize64 / 1MB
        $physical = $os.FreePhysicalMemory / 1024
        $commit = $os.FreeVirtualMemory / 1024
        $logFile.WriteLine("$($watch.Elapsed.TotalSeconds),$($child.Id),$private,$($child.WorkingSet64 / 1MB),$physical,$commit")
        $logFile.Flush()
        if ($private -gt $MemoryLimitMiB) { $reason = "process private commit exceeded $MemoryLimitMiB MiB" }
        elseif ($physical -lt $MinimumFreeMiB -or $commit -lt $MinimumFreeMiB) { $reason = "system free memory fell below $MinimumFreeMiB MiB" }
        elseif ($watch.Elapsed.TotalSeconds -gt $TimeoutSeconds) { $reason = "test exceeded $TimeoutSeconds seconds" }
        if ($reason) {
            # Only the exact child launched above is stopped. A guarded stop is
            # an incomplete test, never a successful residency measurement.
            if (-not $child.HasExited) { $child.Kill(); $child.WaitForExit() }
            break
        }
        Start-Sleep -Milliseconds 500
    }
    $child.WaitForExit()
    Write-Output $outputTask.GetAwaiter().GetResult()
    $errors = $errorTask.GetAwaiter().GetResult()
    if ($errors) { [Console]::Error.WriteLine($errors) }
    if ($reason) { [Console]::Error.WriteLine("Stopped owned test PID $($child.Id): $reason"); exit 42 }
    Write-Output "Guarded test exited $($child.ExitCode) after $($watch.Elapsed.TotalSeconds) seconds"
    exit $child.ExitCode
} finally {
    if (-not $child.HasExited) { $child.Kill(); $child.WaitForExit() }
    $logFile.Dispose()
    $child.Dispose()
}
