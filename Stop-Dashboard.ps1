[CmdletBinding(SupportsShouldProcess)]
param()
$ErrorActionPreference = 'Stop'
$socket = Get-NetTCPConnection -LocalAddress '127.0.0.1' -LocalPort 8050 -State Listen -ErrorAction SilentlyContinue
if (-not $socket) { Write-Output 'Dashboard is already stopped.'; return }
$server = Get-CimInstance Win32_Process -Filter "ProcessId=$($socket.OwningProcess)"
$launcher = Get-CimInstance Win32_Process -Filter "ProcessId=$($server.ParentProcessId)"
$venv = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
if (($server.ExecutablePath -ne $venv -and $launcher.ExecutablePath -ne $venv) -or
    $server.Name -ne 'python.exe' -or $server.CommandLine -notmatch '\s"?app\.py"?\s*$') {
    throw 'Port 8050 is not identified as this pyUAV dashboard. No process stopped.'
}
if ($PSCmdlet.ShouldProcess("pyUAV dashboard PID $($server.ProcessId)",'Stop')) {
    Stop-Process -Id $server.ProcessId
}
