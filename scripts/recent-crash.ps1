# Report the last few application-error events, so a silently-vanished process
# (no exit code, no console) can be told apart from "the user closed the window".
# ASCII only: this file is read by Windows PowerShell 5.1 as ANSI.
$since = (Get-Date).AddMinutes(-15)
$events = Get-WinEvent -FilterHashtable @{ LogName = 'Application'; StartTime = $since } -ErrorAction SilentlyContinue |
    Where-Object { $_.Id -in 1000, 1001, 1026 }
if (-not $events) {
    Write-Output "no crash events in the last 15 minutes"
    exit 0
}
foreach ($event in ($events | Select-Object -First 3)) {
    $lines = ($event.Message -split "`r?`n") | Where-Object { $_.Trim() -ne '' } | Select-Object -First 5
    Write-Output ("{0} | {1}" -f $event.TimeCreated.ToString('HH:mm:ss'), $event.ProviderName)
    foreach ($line in $lines) { Write-Output ("    " + $line.Trim()) }
}
