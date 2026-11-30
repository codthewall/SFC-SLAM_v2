# Render a dense point cloud preview PNG from the CSV written by sfc_dense_map.
# Usage:
#   powershell -NoProfile -ExecutionPolicy Bypass -File tools/figures/render_pointcloud.ps1 `
#     -Csv results/dense_map.csv -Out results/fig_dense.png
# ASCII only on purpose: PowerShell 5.1 decodes BOM-less UTF-8 as ANSI and can swallow quotes.
param(
  [Parameter(Mandatory = $true)][string]$Csv,
  [Parameter(Mandatory = $true)][string]$Out,
  [string]$Title = "SFC-SLAM_v2 dense map - TUM fr1_desk2 (633 frames)",
  [double]$VoxelMeters = 0.01,
  [int]$MaxPoints = 160000,
  [int]$Dot = 1,
  [int]$PanelWidth = 760,
  [int]$PanelHeight = 640
)

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing

$xs = New-Object 'System.Collections.Generic.List[double]'
$ys = New-Object 'System.Collections.Generic.List[double]'
$zs = New-Object 'System.Collections.Generic.List[double]'
$rs = New-Object 'System.Collections.Generic.List[int]'
$gs = New-Object 'System.Collections.Generic.List[int]'
$bs = New-Object 'System.Collections.Generic.List[int]'

$lines = [System.IO.File]::ReadAllLines((Resolve-Path $Csv))
$total = 0
for ($i = 1; $i -lt $lines.Length; $i++) {
  $line = $lines[$i]
  if ([string]::IsNullOrWhiteSpace($line)) { continue }
  $parts = $line.Split(',')
  if ($parts.Length -lt 6) { continue }
  $total++
  if ($total -gt $MaxPoints) { continue }
  $xs.Add([double]::Parse($parts[0], [System.Globalization.CultureInfo]::InvariantCulture))
  $ys.Add([double]::Parse($parts[1], [System.Globalization.CultureInfo]::InvariantCulture))
  $zs.Add([double]::Parse($parts[2], [System.Globalization.CultureInfo]::InvariantCulture))
  $rs.Add([int]$parts[3]); $gs.Add([int]$parts[4]); $bs.Add([int]$parts[5])
}
$count = $xs.Count
if ($count -eq 0) { throw "no points parsed from $Csv" }

function Get-Range($values) {
  $lo = [double]::MaxValue; $hi = [double]::MinValue
  foreach ($v in $values) { if ($v -lt $lo) { $lo = $v }; if ($v -gt $hi) { $hi = $v } }
  return @($lo, $hi)
}
$xr = Get-Range $xs; $yr = Get-Range $ys; $zr = Get-Range $zs

$W = $PanelWidth * 2 + 120; $H = $PanelHeight + 300
$bmp = New-Object System.Drawing.Bitmap($W, $H)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::None
$g.Clear([System.Drawing.Color]::White)

$fontTitle = New-Object System.Drawing.Font('Segoe UI', 22, [System.Drawing.FontStyle]::Bold)
$fontSub = New-Object System.Drawing.Font('Segoe UI', 12)
$fontPanel = New-Object System.Drawing.Font('Segoe UI', 13, [System.Drawing.FontStyle]::Bold)
$fontSmall = New-Object System.Drawing.Font('Consolas', 11)
$brushTitle = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(22, 24, 30))
$brushText = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(96, 100, 110))
$brushGrid = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(230, 232, 238), 1)
$brushAxis = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(200, 203, 212), 1)

$g.DrawString($Title, $fontTitle, $brushTitle, 40, 28)
$g.DrawString(("voxel {0} m | points drawn {1:N0} of {2:N0} | bbox {3:N2} x {4:N2} x {5:N2} m" -f `
  $VoxelMeters, $count, $total, ($xr[1] - $xr[0]), ($yr[1] - $yr[0]), ($zr[1] - $zr[0])), $fontSub, $brushText, 42, 70)

# Panel geometry.
$pad = 40
$ax = $pad; $ay = 120; $aw = $PanelWidth; $ah = $PanelHeight
$bx = $ax + $aw + 40; $by = $ay; $bw = $aw; $bh = $PanelHeight

$g.DrawRectangle($brushAxis, $ax, $ay, $aw, $ah)
$g.DrawString("A - top view (X-Z)", $fontPanel, $brushTitle, ($ax + 10), ($ay + 8))
$g.DrawRectangle($brushAxis, $bx, $by, $bw, $bh)
$g.DrawString("B - side view (X-Y, height horizontal)", $fontPanel, $brushTitle, ($bx + 10), ($by + 8))

# Grid every 1 m in world units.
function Draw-Grid($ox, $oy, $w, $h, $lo, $hi, $lo2, $hi2) {
  $span = [Math]::Max($hi - $lo, 1e-6)
  $span2 = [Math]::Max($hi2 - $lo2, 1e-6)
  $scale = [Math]::Min($w / $span, $h / $span2) * 0.92
  $cx = $ox + ($w - $span * $scale) / 2 - $lo * $scale
  $cy = $oy + ($h + $span2 * $scale) / 2 + $lo2 * $scale
  for ($v = [Math]::Ceiling($lo); $v -le $hi; $v += 1.0) {
    $px = $cx + $v * $scale
    $g.DrawLine($brushGrid, [single]$px, [single]$oy, [single]$px, [single]($oy + $h))
    $g.DrawString([string][int]$v, $fontSmall, $brushText, [single]($px - 8), [single]($oy + $h - 18))
  }
  for ($v = [Math]::Ceiling($lo2); $v -le $hi2; $v += 1.0) {
    $py = $cy - $v * $scale
    $g.DrawLine($brushGrid, [single]$ox, [single]$py, [single]($ox + $w), [single]$py)
    $g.DrawString([string][int]$v, $fontSmall, $brushText, [single]($ox + 4), [single]($py - 16))
  }
  return @($cx, $cy, $scale)
}

function Draw-Dot($px, $py, $col) {
  for ($dy = 0; $dy -lt $Dot; ++$dy) {
    for ($dx = 0; $dx -lt $Dot; ++$dx) {
      $ix = [int]($px) + $dx; $iy = [int]($py) + $dy
      if ($ix -ge 0 -and $iy -ge 0 -and $ix -lt $bmp.Width -and $iy -lt $bmp.Height) {
        $bmp.SetPixel($ix, $iy, $col)
      }
    }
  }
}

$top = Draw-Grid $ax $ay $aw $ah $xr[0] $xr[1] $zr[0] $zr[1]
$side = Draw-Grid $bx $by $bw $bh $xr[0] $xr[1] $yr[0] $yr[1]

# Draw points back to front in the top view so near surfaces win.
$step = [Math]::Max(1, [int]($count / 600000))
for ($i = 0; $i -lt $count; $i += $step) {
  $px = $top[0] + $xs[$i] * $top[2]
  $py = $top[1] - $zs[$i] * $top[2]
  if ($px -lt $ax -or $px -gt ($ax + $aw) -or $py -lt $ay -or $py -gt ($ay + $ah)) { continue }
  $col = [System.Drawing.Color]::FromArgb(255, $rs[$i], $gs[$i], $bs[$i])
  $bmp.SetPixel([int]$px, [int]$py, $col)
}
for ($i = 0; $i -lt $count; $i += $step) {
  $px = $side[0] + $xs[$i] * $side[2]
  $py = $side[1] - $ys[$i] * $side[2]
  if ($px -lt $bx -or $px -gt ($bx + $bw) -or $py -lt $by -or $py -gt ($by + $bh)) { continue }
  $col = [System.Drawing.Color]::FromArgb(255, $rs[$i], $gs[$i], $bs[$i])
  $bmp.SetPixel([int]$px, [int]$py, $col)
}

$g.DrawString(("A: floor plan of the fused cloud. B: same cloud seen from the front (X horizontal, Y = height)." ), $fontSmall, $brushText, $pad, 790)
$g.DrawString(("Colour is the averaged RGB of each voxel; the grid is 1 m. Points come from sfc_dense_map.exe (voxel {0} m, pixel stride 2)." -f $VoxelMeters), $fontSmall, $brushText, $pad, 812)
$g.DrawString("Source: tools/dense_map.cpp + tools/figures/render_pointcloud.ps1", $fontSmall, $brushText, $pad, 834)

$dir = Split-Path -Parent $Out
if ($dir -and -not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }
$bmp.Save($Out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
Write-Output "saved $Out"
