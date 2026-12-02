# Render a 4-panel comparison figure: estimate vs TUM ground truth.
# Usage:
#   node build/plot_png_data.js    <gt.txt> <est.txt> <prefix>
#   node build/plot_compare_data.js <gt.txt> <est.txt> <prefix>
#   powershell -NoProfile -File build/render_compare.ps1 -Prefix build/plot_cmp -Out results/fig_compare.png
param(
  [string]$Prefix = "build/plot_cmp",
  [string]$Out = "results/fig_compare.png",
  [string]$Caption = "SFC-SLAM_v2 vs TUM fr1_desk2 ground truth",
  [string]$Subtitle = "633 frames, Release build, default config"
)
$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Drawing

function Read-Pairs([string]$path) {
  $pts = New-Object System.Collections.ArrayList
  foreach ($line in Get-Content -Path $path) {
    $t = $line.Trim()
    if ($t.Length -eq 0) { continue }
    $f = $t -split '\s+'
    [void]$pts.Add([pscustomobject]@{ A = [double]$f[0]; B = [double]$f[1] })
  }
  return $pts
}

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

$gt = Read-Pairs "$Prefix`_gt.csv"
$est = Read-Pairs "$Prefix`_est.csv"
$err = Read-Rows "$Prefix`_err.csv" 3
$cum = Read-Rows "$Prefix`_cum.csv" 5
$hist = Read-Rows "$Prefix`_hist.csv" 2
$summary = Get-Content "$Prefix`_cmp.json" -Raw | ConvertFrom-Json
if ($gt.Count -lt 2 -or $est.Count -lt 2) { throw "trajectory csv too short" }

$W = 1600; $H = 1240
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
$brushTitle = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(24, 32, 44))
$brushText = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(88, 96, 108))
$brushMuted = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(140, 146, 156))
$penGrid = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(230, 228, 222), 1)
$penFrame = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(206, 206, 200), 1)
$penGt = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(150, 158, 172), 2.4)
$penGtDash = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(150, 158, 172), 1.2)
$penGtDash.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dash
$penEst = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(206, 62, 62), 1.9)
$penErr = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(214, 150, 40), 1.4)
$penMed = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(150, 120, 200), 1.3)
$penMed.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dash
$penP95 = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(120, 150, 200), 1.1)
$penP95.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dot
$brushEst = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(206, 62, 62))
$brushGt = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(150, 158, 172))
$brushHist = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(206, 130, 60))

$g.DrawString($Caption, $fontTitle, $brushTitle, 34, 20)
$g.DrawString($Subtitle, $fontSub, $brushText, 36, 56)

# ---- metric cards ----
$cards = @(
  @{ L = "ATE RMSE"; V = ("{0:N1} mm" -f $summary.ateRmseMm); S = "TUM benchmark metric" },
  @{ L = "ATE median / p95"; V = ("{0:N1} / {1:N1}" -f $summary.ateMedianMm, $summary.ateP95Mm); S = "mm, per-frame" },
  @{ L = "ATE max"; V = ("{0:N1} mm" -f $summary.ateMaxMm); S = "worst associated frame" },
  @{ L = "path length"; V = ("{0:N2} m" -f $summary.pathEstM); S = ("GT {0:N2} m, ratio {1:N3}x" -f $summary.pathGtM, $summary.scaleRatio) }
)
$cx = 60
$cy = 78
$cw = 358
foreach ($c in $cards) {
  $rect = New-Object System.Drawing.RectangleF([float]$cx, [float]$cy, [float]($cw - 18), [float]84)
  $g.DrawRectangle($penFrame, $cx, $cy, ($cw - 18), 84)
  $g.DrawString($c.L, $fontSmall, $brushMuted, ($cx + 14), ($cy + 10))
  $g.DrawString($c.V, $fontBig, $brushTitle, ($cx + 12), ($cy + 26))
  $g.DrawString($c.S, $fontSmall, $brushText, ($cx + 14), ($cy + 62))
  $cx += $cw
}

# ---- shared extent for the two trajectory panels ----
$minX = [double]::MaxValue; $maxX = [double]::MinValue
$minZ = [double]::MaxValue; $maxZ = [double]::MinValue
foreach ($p in $gt) { if ($p.A -lt $minX) { $minX = $p.A }; if ($p.A -gt $maxX) { $maxX = $p.A }; if ($p.B -lt $minZ) { $minZ = $p.B }; if ($p.B -gt $maxZ) { $maxZ = $p.B } }
foreach ($p in $est) { if ($p.A -lt $minX) { $minX = $p.A }; if ($p.A -gt $maxX) { $maxX = $p.A }; if ($p.B -lt $minZ) { $minZ = $p.B }; if ($p.B -gt $maxZ) { $maxZ = $p.B } }
$minX -= 0.25; $maxX += 0.25; $minZ -= 0.25; $maxZ += 0.25

# ---- panel A: top view ----
$ax = 60; $ay = 190; $aw = 730; $ah = 430
$g.DrawRectangle($penFrame, $ax, $ay, $aw, $ah)
$g.DrawString("A - top view (X-Z), grey = GT, red = estimate", $fontPanel, $brushTitle, ($ax + 14), ($ay + 10))
$scaleA = [Math]::Min(($aw - 30) / ($maxX - $minX), ($ah - 56) / ($maxZ - $minZ))
$offXA = $ax + 15 + ((($aw - 30) - ($maxX - $minX) * $scaleA) / 2)
$offYA = $ay + 46 + ((($ah - 56) - ($maxZ - $minZ) * $scaleA) / 2)
function PXA([double]$x) { return $offXA + ($x - $minX) * $scaleA }
function PYA([double]$z) { return $offYA + ($maxZ - $z) * $scaleA }

$gx = [Math]::Ceiling($minX * 2) / 2
while ($gx -le $maxX) { $x1 = PXA $gx; $g.DrawLine($penGrid, $x1, $ay + 42, $x1, $ay + $ah - 8); $gx += 0.5 }
$gz = [Math]::Ceiling($minZ * 2) / 2
while ($gz -le $maxZ) { $y1 = PYA $gz; $g.DrawLine($penGrid, $ax + 8, $y1, $ax + $aw - 8, $y1); $gz += 0.5 }

$pathGt = New-Object System.Drawing.Drawing2D.GraphicsPath
$ptsGt = New-Object 'System.Drawing.PointF[]' $gt.Count
for ($i = 0; $i -lt $gt.Count; $i++) { $ptsGt[$i] = New-Object System.Drawing.PointF([float](PXA $gt[$i].A), [float](PYA $gt[$i].B)) }
$pathGt.AddLines($ptsGt)
$g.DrawPath($penGt, $pathGt)

$pathEst = New-Object System.Drawing.Drawing2D.GraphicsPath
$ptsEst = New-Object 'System.Drawing.PointF[]' $est.Count
for ($i = 0; $i -lt $est.Count; $i++) { $ptsEst[$i] = New-Object System.Drawing.PointF([float](PXA $est[$i].A), [float](PYA $est[$i].B)) }
$pathEst.AddLines($ptsEst)
$g.DrawPath($penEst, $pathEst)

# ---- panel B: side view (X-Y) ----
$bx = 810; $by = 190; $bw = 730; $bh = 430
$g.DrawRectangle($penFrame, $bx, $by, $bw, $bh)
$g.DrawString("B - side view (X-Y), shows vertical drift", $fontPanel, $brushTitle, ($bx + 14), ($by + 10))

$minY = [double]::MaxValue; $maxY = [double]::MinValue
foreach ($r in $cum) { }
$views = Read-Rows "$Prefix`_views.csv" 7
foreach ($v in $views) {
  if ($v.C3 -lt $minY) { $minY = $v.C3 }
  if ($v.C3 -gt $maxY) { $maxY = $v.C3 }
  if ($v.C6 -lt $minY) { $minY = $v.C6 }
  if ($v.C6 -gt $maxY) { $maxY = $v.C6 }
}
$minY -= 0.15; $maxY += 0.15
$scaleB = [Math]::Min(($bw - 30) / ($maxX - $minX), ($bh - 56) / ($maxY - $minY))
$offXB = $bx + 15 + ((($bw - 30) - ($maxX - $minX) * $scaleB) / 2)
$offYB = $by + 46 + ((($bh - 56) - ($maxY - $minY) * $scaleB) / 2)
function PXB([double]$x) { return $offXB + ($x - $minX) * $scaleB }
function PYB([double]$y) { return $offYB + ($maxY - $y) * $scaleB }

$gx = [Math]::Ceiling($minX * 2) / 2
while ($gx -le $maxX) { $x1 = PXB $gx; $g.DrawLine($penGrid, $x1, $by + 42, $x1, $by + $bh - 8); $gx += 0.5 }

$ptsGtB = New-Object 'System.Drawing.PointF[]' $views.Count
$ptsEstB = New-Object 'System.Drawing.PointF[]' $views.Count
for ($i = 0; $i -lt $views.Count; $i++) {
  $ptsGtB[$i] = New-Object System.Drawing.PointF([float](PXB $views[$i].C4), [float](PYB $views[$i].C6))
  $ptsEstB[$i] = New-Object System.Drawing.PointF([float](PXB $views[$i].C1), [float](PYB $views[$i].C3))
}
$pathGtB = New-Object System.Drawing.Drawing2D.GraphicsPath
$pathGtB.AddLines($ptsGtB)
$g.DrawPath($penGt, $pathGtB)
$pathEstB = New-Object System.Drawing.Drawing2D.GraphicsPath
$pathEstB.AddLines($ptsEstB)
$g.DrawPath($penEst, $pathEstB)

# ---- panel C: per-frame error ----
$cx2 = 60; $cy2 = 660; $cw2 = 730; $ch2 = 250
$g.DrawRectangle($penFrame, $cx2, $cy2, $cw2, $ch2)
$g.DrawString("C - per-frame absolute position error (mm)", $fontPanel, $brushTitle, ($cx2 + 14), ($cy2 + 10))
$maxErr = [Math]::Ceiling(($summary.ateMaxMm + 10) / 25) * 25
$plotX = $cx2 + 58; $plotY = $cy2 + 46; $plotW = $cw2 - 92; $plotH = $ch2 - 84
$g.DrawLine($penFrame, $plotX, $plotY + $plotH, $plotX + $plotW, $plotY + $plotH)
$g.DrawLine($penFrame, $plotX, $plotY, $plotX, $plotY + $plotH)
$tick = 0
while ($tick -le $maxErr) {
  $ty = $plotY + $plotH - ($tick / $maxErr) * $plotH
  $g.DrawLine($penGrid, $plotX, $ty, $plotX + $plotW, $ty)
  $g.DrawString([string][int]$tick, $fontSmall, $brushText, $plotX - 40, $ty - 8)
  $tick += ($maxErr / 4)
}
$n = $err.Count
$errPts = New-Object 'System.Drawing.PointF[]' $n
for ($i = 0; $i -lt $n; $i++) {
  $px = $plotX + ($i / [Math]::Max(1, $n - 1)) * $plotW
  $py = $plotY + $plotH - ($err[$i].C1 / $maxErr) * $plotH
  $errPts[$i] = New-Object System.Drawing.PointF([float]$px, [float]$py)
}
$errPath = New-Object System.Drawing.Drawing2D.GraphicsPath
$errPath.AddLines($errPts)
$g.DrawPath($penErr, $errPath)
foreach ($lvl in @(@{ V = [double]$summary.ateMedianMm; P = $penMed; T = ("median {0:N1}" -f $summary.ateMedianMm) }, @{ V = [double]$summary.ateP95Mm; P = $penP95; T = ("p95 {0:N1}" -f $summary.ateP95Mm) })) {
  $ly = $plotY + $plotH - ($lvl.V / $maxErr) * $plotH
  $g.DrawLine($lvl.P, $plotX, $ly, $plotX + $plotW, $ly)
  $g.DrawString(($lvl.T + " mm"), $fontSmall, $brushText, ($plotX + $plotW - 92), ($ly - 15))
}
$g.DrawString("frame", $fontSmall, $brushText, ($plotX + $plotW - 34), ($plotY + $plotH + 6))

# ---- panel D: cumulative path length ----
$dx = 810; $dy = 660; $dw = 730; $dh = 250
$g.DrawRectangle($penFrame, $dx, $dy, $dw, $dh)
$g.DrawString(("D - cumulative travelled distance: estimate gains {0:N0}%" -f (($summary.scaleRatio - 1) * 100)), $fontPanel, $brushTitle, ($dx + 14), ($dy + 10))
$maxLen = [Math]::Ceiling(($summary.pathEstM * 1000) / 2000) * 2000
$plotX2 = $dx + 66; $plotY2 = $dy + 46; $plotW2 = $dw - 100; $plotH2 = $dh - 84
$g.DrawLine($penFrame, $plotX2, $plotY2 + $plotH2, $plotX2 + $plotW2, $plotY2 + $plotH2)
$g.DrawLine($penFrame, $plotX2, $plotY2, $plotX2, $plotY2 + $plotH2)
$tick2 = 0
while ($tick2 -le $maxLen) {
  $ty2 = $plotY2 + $plotH2 - ($tick2 / $maxLen) * $plotH2
  $g.DrawLine($penGrid, $plotX2, $ty2, $plotX2 + $plotW2, $ty2)
  $g.DrawString(("{0:N0}" -f ($tick2 / 1000)), $fontSmall, $brushText, ($plotX2 - 40), ($ty2 - 8))
  $tick2 += ($maxLen / 4)
}
$m = $cum.Count
$ptsCumGt = New-Object 'System.Drawing.PointF[]' $m
$ptsCumEst = New-Object 'System.Drawing.PointF[]' $m
for ($i = 0; $i -lt $m; $i++) {
  $px = $plotX2 + ($i / [Math]::Max(1, $m - 1)) * $plotW2
  $ptsCumGt[$i] = New-Object System.Drawing.PointF([float]$px, [float]($plotY2 + $plotH2 - ($cum[$i].C1 / $maxLen) * $plotH2))
  $ptsCumEst[$i] = New-Object System.Drawing.PointF([float]$px, [float]($plotY2 + $plotH2 - ($cum[$i].C2 / $maxLen) * $plotH2))
}
$pathCumGt = New-Object System.Drawing.Drawing2D.GraphicsPath
$pathCumGt.AddLines($ptsCumGt)
$g.DrawPath($penGt, $pathCumGt)
$pathCumEst = New-Object System.Drawing.Drawing2D.GraphicsPath
$pathCumEst.AddLines($ptsCumEst)
$g.DrawPath($penEst, $pathCumEst)
$g.DrawString("metres (cumulative)", $fontSmall, $brushText, ($plotX2 - 4), ($plotY2 - 18))
$g.DrawString("frame", $fontSmall, $brushText, ($plotX2 + $plotW2 - 34), ($plotY2 + $plotH2 + 6))

# ---- panel E: error histogram ----
$ex = 60; $ey = 930; $ew = 1480; $eh = 200
$g.DrawRectangle($penFrame, $ex, $ey, $ew, $eh)
$g.DrawString("E - distribution of per-frame ATE (10 mm bins)", $fontPanel, $brushTitle, ($ex + 14), ($ey + 10))
$maxCount = 1
foreach ($h in $hist) { if ($h.C1 -gt $maxCount) { $maxCount = $h.C1 } }
$plotX3 = $ex + 70; $plotY3 = $ey + 46; $plotW3 = $ew - 120; $plotH3 = $eh - 80
$g.DrawLine($penFrame, $plotX3, $plotY3 + $plotH3, $plotX3 + $plotW3, $plotY3 + $plotH3)
$bw3 = $plotW3 / $hist.Count
for ($i = 0; $i -lt $hist.Count; $i++) {
  $hgt = ($hist[$i].C1 / $maxCount) * $plotH3
  $rx = $plotX3 + $i * $bw3 + 2
  $ry = $plotY3 + $plotH3 - $hgt
  $g.FillRectangle($brushHist, [float]$rx, [float]$ry, [float]($bw3 - 6), [float]$hgt)
  if ($hist[$i].C1 -gt 0) {
    $g.DrawString([string][int]$hist[$i].C1, $fontSmall, $brushText, [float]($rx + 4), [float]($ry - 16))
  }
  $label = if ($i -eq ($hist.Count - 1)) { "160+" } else { [string][int]$hist[$i].C0 }
  $g.DrawString($label, $fontSmall, $brushMuted, [float]($rx + 2), [float]($plotY3 + $plotH3 + 6))
}
$g.DrawString("count", $fontSmall, $brushText, ($plotX3 - 52), ($plotY3 - 6))

# ---- footer ----
$footer1 = "associated {0} / {5} frames   |   ATE RMSE {1:N2} mm   median {2:N2} mm   p95 {3:N2} mm   max {4:N2} mm" -f $summary.associated, $summary.ateRmseMm, $summary.ateMedianMm, $summary.ateP95Mm, $summary.ateMaxMm, $summary.totalFrames
$footer2 = "aligned by polar decomposition of the cross-covariance on associated samples (|dt| <= 0.02 s), scale not estimated (TUM convention). evaluate: build/msvc/sfc_evaluate.exe --max-diff 0.02 --outlier 0.5"
$g.DrawString($footer1, $fontSub, $brushText, 62, 1150)
$g.DrawString($footer2, $fontSmall, $brushMuted, 62, 1178)

$dir = Split-Path -Parent $Out
if ($dir -and -not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }
$bmp.Save((Resolve-Path -LiteralPath ".").Path + "\" + $Out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
Write-Output ("saved " + $Out)
