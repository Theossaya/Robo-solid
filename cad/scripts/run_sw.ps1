# Run a CAD script with a watchdog: kills it on timeout and cancels any modal "Modify" box SolidWorks shows.
# Usage: powershell -File cad\scripts\run_sw.ps1 <script.py> [args...]   (timeout via $env:SW_TIMEOUT, default 240 s)
param([Parameter(Mandatory)][string]$Script, [Parameter(ValueFromRemainingArguments)][string[]]$Rest)
Add-Type @"
using System; using System.Runtime.InteropServices;
public class SwWatch { [DllImport("user32.dll", CharSet=CharSet.Unicode)] public static extern IntPtr FindWindow(string c, string t);
 [DllImport("user32.dll")] public static extern bool PostMessage(IntPtr h, uint m, IntPtr w, IntPtr l); }
"@
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$py = Join-Path $root ".venv\Scripts\python.exe"
$timeout = if ($env:SW_TIMEOUT) { [int]$env:SW_TIMEOUT } else { 240 }
$log = Join-Path $env:TEMP ("sw_" + [IO.Path]::GetFileNameWithoutExtension($Script) + ".log")
$argv = @("-u", $Script) + @($Rest | Where-Object { $_ })
$proc = Start-Process -FilePath $py -ArgumentList $argv -WorkingDirectory $PSScriptRoot `
        -RedirectStandardOutput $log -RedirectStandardError "$log.err" -PassThru -NoNewWindow
if (-not $proc) { "WATCHDOG: failed to start $Script"; exit 1 }
$t0 = Get-Date; $dialog = $false
while (-not $proc.HasExited) {
    Start-Sleep -Milliseconds 500
    $h = [SwWatch]::FindWindow($null, "Modify")
    if ($h -ne [IntPtr]::Zero) { $dialog = $true; [SwWatch]::PostMessage($h, 0x0111, [IntPtr]2, [IntPtr]::Zero) | Out-Null }
    if (((Get-Date) - $t0).TotalSeconds -gt $timeout) { Stop-Process $proc.Id -Force; "WATCHDOG: timeout after $timeout s"; break }
}
Get-Content $log
$err = Get-Content "$log.err" -ErrorAction SilentlyContinue | Where-Object { $_ -notmatch '^\s*$' }
if ($err) { $err | Select-Object -Last 8 }
if ($dialog) { "WATCHDOG: cancelled a modal 'Modify' dialog during this run" }
