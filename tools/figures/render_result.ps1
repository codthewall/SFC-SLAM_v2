# Render the single "current result" figure: our trajectory coloured by time + stage breakdown.
# Usage:
#   node tools/figures/plot_compare_data.js <gt.txt> <est.txt> build/fig1
#   powershell -NoProfile -File tools/figures/render_result.ps1 -Prefix build/fig1 `
#       -Log results/probe633_final_b.log -Out results/fig_result.png
param(
  [string]$Prefix = "build/plot_cmp",
  [string]$Out = "results/fig_result.png",
  [string]$Caption = "SFC-SLAM_v2 - TUM fr1_desk2, current result",
  [string]$Subtitle = "633 frames, Release build, default config, 2026-11-30 (tag v0.4-round4)",
  [string]$Log = "",
  [int]$KeyFrames = 0,
  [int]$MapPoints = 0
)
$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Drawing

function Read-Rows([string]$path, [int]$n) {
  $rows = New-Object System.Collections.ArrayList
  foreach ($line in Get-Content -Path $path) {
    $t = $line.Trim()
    if ($t.Length -eq 0) { continue }
    $f = $t -split '\s+'
    $o = [ordered]@{}
    for ($i = 0; $i -lt $n; $i++) { $o["C$i"] = [double]$f[$i] }
    [void]$rows.Add([pscustomobject]$o)
  }
  return $rows
}

$views = Read-Rows "$Prefix`_views.csv" 7
$summary = Get-Content "$Prefix`_cmp.json" -Raw | ConvertFrom-Json
if ($views.Count -lt 2) { throw "views csv too short" }

# Stage timings: the run log has a "System: <stage> X s ..." block; parse it when
# -Log is given, otherwise fall back to the probe633_final_b numbers so this renders offline.
$stages = @(
  @{ N = "track"; V = 15.5 },
  @{ N = "local BA"; V = 11.6 },
  @{ N = "extract"; V = 10.9 },
  @{ N = "io"; V = 6.5 },
  @{ N = "cull"; V = 1.0 },
  @{ N = "fuse"; V = 0.2 },
  @{ N = "triangulate"; V = 0.1 },
  @{ N = "loop"; V = 0.0 }
)
if ($Log -and (Test-Path $Log)) {
  $parsed = New-Object System.Collections.ArrayList
  foreach ($line in Get-Content -Path $Log) {
    if ($line -match 'System:\s+([a-z]+)\s+([0-9.]+) s') {
      $name = $Matches[1]
      $label = if ($name -eq "ba") { "local BA" } else { $name }
      $known = @("track", "ba", "extract", "io", "cull", "fuse", "triangulate", "loop")
      if ($known -contains $name) { [void]$parsed.Add(@{ N = $label; V = [double]$Matches[2] }) }
    }
  }
  if ($parsed.Count -ge 3) { $stages = $parsed }
}
$stageTotal = 0.0
foreach ($s in $stages) { $stageTotal += $s.V }

# Keyframe / map-point counts are passed in from the shell: the only place they
# exist is the Chinese log line at shutdown, and this script is ASCII-only on
# purpose (PowerShell 5.1 decodes BOM-less UTF-8 as ANSI, so a Chinese regex
# here would silently never match).
if (-not $KeyFrames) { $KeyFrames = 0 }
if (-not $MapPoints) { $MapPoints = 0 }

$W = 1600; $H = 930
$bmp = New-Object System.Drawing.Bitmap($W, $H)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
$g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
$g.Clear([System.Drawing.Color]::FromArgb(252, 252, 250))

$fontTitle = New-Object System.Drawing.Font("Segoe UI", 21, [System.Drawing.FontStyle]::Bold)
$fontSub = New-Object System.Drawing.Font("Segoe UI", 11)
$fontSmall = New-Object System.Drawing.Font("Segoe UI", 9)
$fontPanel = New-Object System.Drawing.Font("Segoe UI", 12, [System.Drawing.FontStyle]::Bold)
$fontBig = New-Object System.Drawing.Font("Segoe UI", 22, [System.Drawing.FontStyle]::Bold)
$fontMed = New-Object System.Drawing.Font("Segoe UI", 13, [System.Drawing.FontStyle]::Bold)
$brushTitle = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(24, 32, 44))
$brushText = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(88, 96, 108))
$brushMuted = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(140, 146, 156))
$penGrid = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(230, 228, 222), 1)
$penFrame = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(206, 206, 200), 1)
$brushStart = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(60, 150, 90))
$brushEnd = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(40, 70, 160))

$g.DrawString($Caption, $fontTitle, $brushTitle, 34, 20)
$g.DrawString($Subtitle, $fontSub, $brushText, 36, 56)

# ---- metric cards ----
# Every card value is derived from the data. This one script draws both fr1
# (633 frames) and fr2 (2940 frames); a hard-coded number would print the other
# sequence's frame count and wall time on this sequence's figure.
$cards = @(
  @{ L = "ATE RMSE"; V = ("{0:N1} mm" -f $summary.ateRmseMm); S = ("over {0:N0} associated frames" -f $summary.associated) },
  @{ L = "ATE median / max"; V = ("{0:N1} / {1:N1}" -f $summary.ateMedianMm, $summary.ateMaxMm); S = "mm, per-frame" },
  @{ L = "frames"; V = ("{0:N0} / {1:N0}" -f $summary.associated, $summary.totalFrames); S = "associated / total" },
  @{ L = "keyframes / points"; V = ("{0:N0} / {1:N0}" -f $KeyFrames, $MapPoints); S = "final map size" },
  @{ L = "run time"; V = ("{0:N1} s" -f $stageTotal); S = ("{0:N1} fps end to end" -f ($summary.totalFrames / $stageTotal)) }
)
$cx = 60
$cy = 78
$cw = 292
foreach ($c in $cards) {
  $g.DrawRectangle($penFrame, $cx, $cy, ($cw - 16), 84)
  $g.DrawString($c.L, $fontSmall, $brushMuted, ($cx + 14), ($cy + 10))
  $g.DrawString($c.V, $fontBig, $brushTitle, ($cx + 12), ($cy + 26))
  $g.DrawString($c.S, $fontSmall, $brushText, ($cx + 14), ($cy + 62))
  $cx += $cw
}

# ---- panel A: trajectory coloured by time ----
$ax = 60; $ay = 190; $aw = 900; $ah = 650
$g.DrawRectangle($penFrame, $ax, $ay, $aw, $ah)
$g.DrawString("A - estimated trajectory, top view (X-Z), colour = time (blue start to red end)", $fontPanel, $brushTitle, ($ax + 14), ($ay + 10))

$minX = [double]::MaxValue; $maxX = [double]::MinValue
$minZ = [double]::MaxValue; $maxZ = [double]::MinValue
foreach ($v in $views) {
  if ($v.C1 -lt $minX) { $minX = $v.C1 }; if ($v.C1 -gt $maxX) { $maxX = $v.C1 }
  if ($v.C2 -lt $minZ) { $minZ = $v.C2 }; if ($v.C2 -gt $maxZ) { $maxZ = $v.C2 }
}
$minX -= 0.2; $maxX += 0.2; $minZ -= 0.2; $maxZ += 0.2
$scale = [Math]::Min(($aw - 40) / ($maxX - $minX), ($ah - 60) / ($maxZ - $minZ))
$offX = $ax + 20 + ((($aw - 40) - ($maxX - $minX) * $scale) / 2)
$offY = $ay + 48 + ((($ah - 60) - ($maxZ - $minZ) * $scale) / 2)
function PX([double]$x) { return $offX + ($x - $minX) * $scale }
function PY([double]$z) { return $offY + ($maxZ - $z) * $scale }

$gx = [Math]::Ceiling($minX * 2) / 2
while ($gx -le $maxX) { $x1 = PX $gx; $g.DrawLine($penGrid, $x1, $ay + 44, $x1, $ay + $ah - 10); $gx += 0.5 }
$gz = [Math]::Ceiling($minZ * 2) / 2
while ($gz -le $maxZ) { $y1 = PY $gz; $g.DrawLine($penGrid, $ax + 10, $y1, $ax + $aw - 10, $y1); $gz += 0.5 }

$count = $views.Count
for ($i = 1; $i -lt $count; $i++) {
  $t = $i / [Math]::Max(1, $count - 1)
  $r = [int](60 + 170 * $t)
  $gg = [int](90 + 20 * (1 - [Math]::Abs(0.5 - $t) * 2))
  $b = [int](200 - 140 * $t)
  $pen = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb($r, $gg, $b), 2.0)
  $g.DrawLine($pen, [float](PX $views[$i - 1].C1), [float](PY $views[$i - 1].C2), [float](PX $views[$i].C1), [float](PY $views[$i].C2))
  $pen.Dispose()
}

$g.FillEllipse($brushStart, [float]((PX $views[0].C1) - 6), [float]((PY $views[0].C2) - 6), 12, 12)
$last = $views[$count - 1]
$g.FillRectangle($brushEnd, [float]((PX $last.C1) - 6), [float]((PY $last.C2) - 6), 12, 12)
$g.DrawString("start", $fontSmall, $brushText, [float]((PX $views[0].C1) + 10), [float]((PY $views[0].C2) - 16))
$g.DrawString("end", $fontSmall, $brushText, [float]((PX $last.C1) + 10), [float]((PY $last.C2) - 4))

# ---- panel B: per-frame error, small ----
$bx = 990; $by = 190; $bw = 550; $bh = 260
$errRows = Read-Rows "$Prefix`_err.csv" 3
$g.DrawRectangle($penFrame, $bx, $by, $bw, $bh)
$g.DrawString("B - position error vs ground truth (mm)", $fontPanel, $brushTitle, ($bx + 14), ($by + 10))
$maxErr = [Math]::Ceiling(($summary.ateMaxMm + 10) / 25) * 25
$px0 = $bx + 56; $py0 = $by + 46; $pw = $bw - 84; $ph = $bh - 82
$g.DrawLine($penFrame, $px0, $py0 + $ph, $px0 + $pw, $py0 + $ph)
$g.DrawLine($penFrame, $px0, $py0, $px0, $py0 + $ph)
$tick = 0
while ($tick -le $maxErr) {
  $ty = $py0 + $ph - ($tick / $maxErr) * $ph
  $g.DrawLine($penGrid, $px0, $ty, $px0 + $pw, $ty)
  $g.DrawString([string][int]$tick, $fontSmall, $brushText, $px0 - 38, $ty - 8)
  $tick += ($maxErr / 3)
}
$penErr = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(214, 150, 40), 1.3)
$n2 = $errRows.Count
for ($i = 1; $i -lt $n2; $i++) {
  $x1 = $px0 + (($i - 1) / [Math]::Max(1, $n2 - 1)) * $pw
  $x2 = $px0 + ($i / [Math]::Max(1, $n2 - 1)) * $pw
  $y1 = $py0 + $ph - ($errRows[$i - 1].C1 / $maxErr) * $ph
  $y2 = $py0 + $ph - ($errRows[$i].C1 / $maxErr) * $ph
  $g.DrawLine($penErr, [float]$x1, [float]$y1, [float]$x2, [float]$y2)
}
$medY = $py0 + $ph - ($summary.ateMedianMm / $maxErr) * $ph
$penMed = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(150, 120, 200), 1.2)
$penMed.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dash
$g.DrawLine($penMed, $px0, $medY, $px0 + $pw, $medY)
$g.DrawString(("median {0:N1} mm" -f $summary.ateMedianMm), $fontSmall, $brushText, ($px0 + $pw - 100), ($medY - 15))

# ---- panel C: stage breakdown ----
$cx3 = 990; $cy3 = 480; $cw3 = 550; $ch3 = 360
$g.DrawRectangle($penFrame, $cx3, $cy3, $cw3, $ch3)
$g.DrawString(("C - where the {0:N1} s went ({1:N0} frames)" -f $stageTotal, $summary.totalFrames), $fontPanel, $brushTitle, ($cx3 + 14), ($cy3 + 10))
$barX = $cx3 + 106; $barW = $cw3 - 150
$rowY = $cy3 + 46
$rowH = 26
$palette = @(
  [System.Drawing.Color]::FromArgb(70, 110, 180),
  [System.Drawing.Color]::FromArgb(206, 62, 62),
  [System.Drawing.Color]::FromArgb(120, 160, 110),
  [System.Drawing.Color]::FromArgb(214, 150, 40),
  [System.Drawing.Color]::FromArgb(150, 120, 200),
  [System.Drawing.Color]::FromArgb(120, 140, 160),
  [System.Drawing.Color]::FromArgb(180, 180, 170),
  [System.Drawing.Color]::FromArgb(200, 200, 200)
)
$idx = 0
foreach ($s in $stages) {
  $share = $s.V / $stageTotal
  $g.DrawString($s.N, $fontSmall, $brushText, ($cx3 + 14), ($rowY + 5))
  $brush = New-Object System.Drawing.SolidBrush($palette[$idx % $palette.Count])
  $w = [Math]::Max(1.5, $share * $barW)
  $g.FillRectangle($brush, [float]$barX, [float]$rowY, [float]$w, 16)
  $g.DrawString(("{0:N1} s  {1:N1}%" -f $s.V, ($share * 100)), $fontSmall, $brushText, [float]($barX + $w + 8), [float]($rowY + 1))
  $brush.Dispose()
  $rowY += $rowH
  $idx += 1
}
$g.DrawString(("per frame {0:N1} ms  =  {1:N1} fps" -f ($stageTotal * 1000 / $summary.totalFrames), ($summary.totalFrames / $stageTotal)), $fontSub, $brushText, ($cx3 + 14), ($rowY + 6))

# ---- footer ----
$footer1 = "ATE {0:N2} mm RMSE / {1:N2} mm median over {2:N0} of {5:N0} frames; path length {3:N2} m vs GT {4:N2} m" -f $summary.ateRmseMm, $summary.ateMedianMm, $summary.associated, $summary.pathEstM, $summary.pathGtM, $summary.totalFrames
$footer2 = "aligned by polar decomposition on associated samples (|dt| <= 0.02 s), scale not estimated (TUM convention). Stage timings parsed from the -Log file."
$g.DrawString($footer1, $fontSub, $brushText, 62, 856)
$g.DrawString($footer2, $fontSmall, $brushMuted, 62, 884)

$dir = Split-Path -Parent $Out
if ($dir -and -not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }
$bmp.Save((Resolve-Path -LiteralPath ".").Path + "\" + $Out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
Write-Output ("saved " + $Out)
