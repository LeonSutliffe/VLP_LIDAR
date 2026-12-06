# One-time setup on Windows: a private Python environment for the app, plus a
# desktop shortcut. Re-run any time (safe); after a "Pull latest" the app
# updates by itself because it is installed in editable mode.
#
#   cd <VLP_LIDAR checkout>\pc_tool
#   powershell -ExecutionPolicy Bypass -File install_windows.ps1
#
# Uses the newest Python from the py launcher (3.15 is fine). To pick one:
#   powershell -ExecutionPolicy Bypass -File install_windows.ps1 -Python 3.13
param([string]$Python = "3")

$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$venv = Join-Path $here ".venv"

if (-not (Test-Path (Join-Path $venv "Scripts\python.exe"))) {
    Write-Host "Creating Python environment in $venv ..."
    & py "-$Python" -m venv $venv
}
$py = Join-Path $venv "Scripts\python.exe"
$pyw = Join-Path $venv "Scripts\pythonw.exe"
& $py -m pip install --upgrade pip
& $py -m pip install -e "$here[gui,test]"

$desktop = [Environment]::GetFolderPath("Desktop")
$lnk = Join-Path $desktop "VLP_LIDAR processor.lnk"
$ws = New-Object -ComObject WScript.Shell
$s = $ws.CreateShortcut($lnk)
$s.TargetPath = $pyw
$s.Arguments = "-m vlp_process.gui"
$s.WorkingDirectory = $here
$s.IconLocation = (Join-Path $here "vlp_process\gui\vlp_icon.ico") + ",0"
$s.Description = "VLP_LIDAR: raw scans in, point clouds out; flash the head"
$s.Save()
Write-Host ""
Write-Host "Done. Desktop shortcut: $lnk"
Write-Host "Tip: drop scan folders onto the shortcut to open them straight into the queue."
