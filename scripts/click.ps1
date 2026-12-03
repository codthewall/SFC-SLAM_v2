# Click one screen point, e.g. to drive the viewer without a human.
# Usage: powershell -NoProfile -ExecutionPolicy Bypass -File scripts\click.ps1 -X 1938 -Y 259
param(
    [Parameter(Mandatory = $true)][int]$X,
    [Parameter(Mandatory = $true)][int]$Y,
    [int]$Count = 1
)

Add-Type @"
using System;
using System.Runtime.InteropServices;
public class Mouse {
    [DllImport("user32.dll")] public static extern bool SetCursorPos(int x, int y);
    [DllImport("user32.dll")] public static extern void mouse_event(uint flag, uint dx, uint dy, uint data, int extra);
}
"@

for ($i = 0; $i -lt $Count; $i++) {
    [void][Mouse]::SetCursorPos($X, $Y)
    Start-Sleep -Milliseconds 120
    [Mouse]::mouse_event(0x0002, 0, 0, 0, 0)   # left down
    Start-Sleep -Milliseconds 60
    [Mouse]::mouse_event(0x0004, 0, 0, 0, 0)   # left up
    Start-Sleep -Milliseconds 220
}
Write-Output "clicked $Count at $X,$Y"
