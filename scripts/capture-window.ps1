# Capture the main window of a running process by its window handle.
# Usage: powershell -NoProfile -File scripts\capture-window.ps1 -ProcessName sfc_viewer -OutFile results\shot.png [-Print]
# Why: cropping a full-screen capture depends on guessed coordinates; the window moves.
# With -Print the content is rendered by DWM (works even when the window is covered).
param(
    [Parameter(Mandatory = $true)][string]$ProcessName,
    [Parameter(Mandatory = $true)][string]$OutFile,
    [switch]$Print
)

Add-Type -AssemblyName System.Drawing

Add-Type @"
using System;
using System.Runtime.InteropServices;
public struct RECT { public int Left, Top, Right, Bottom; }
public class Win32 {
    [DllImport("user32.dll")]
    public static extern bool GetWindowRect(IntPtr hWnd, out RECT rect);
    [DllImport("user32.dll")]
    public static extern bool SetForegroundWindow(IntPtr hWnd);
    [DllImport("user32.dll")]
    public static extern bool PrintWindow(IntPtr hWnd, IntPtr hdc, uint flags);
}
"@

$proc = Get-Process -Name $ProcessName -ErrorAction SilentlyContinue |
        Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
if ($null -eq $proc) {
    Write-Error "no window found for process $ProcessName"
    exit 1
}

[void][Win32]::SetForegroundWindow($proc.MainWindowHandle)
Start-Sleep -Milliseconds 400

$rect = New-Object RECT
[void][Win32]::GetWindowRect($proc.MainWindowHandle, [ref]$rect)
$width = $rect.Right - $rect.Left
$height = $rect.Bottom - $rect.Top

$bitmap = New-Object System.Drawing.Bitmap $width, $height
$graphics = [System.Drawing.Graphics]::FromImage($bitmap)

if ($Print) {
    # PW_RENDERFULLCONTENT = 2：让 DWM 把窗口重绘到我们的 DC，遮挡与否无关。
    $hdc = $graphics.GetHdc()
    $ok = [Win32]::PrintWindow($proc.MainWindowHandle, $hdc, 2)
    $graphics.ReleaseHdc($hdc)
    if (-not $ok) {
        Write-Error "PrintWindow failed"
        exit 1
    }
} else {
    $graphics.CopyFromScreen($rect.Left, $rect.Top, 0, 0, (New-Object System.Drawing.Size $width, $height))
}

$bitmap.Save($OutFile)
Write-Output "$OutFile ${width}x${height} at $($rect.Left),$($rect.Top)"
