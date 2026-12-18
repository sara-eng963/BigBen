$f = Join-Path $env:TEMP 'bigben_status.txt'
$Host.UI.RawUI.WindowTitle = 'BigBen tuning instructions'
$last = ''
while ($true) {
  try { $t = Get-Content $f -Raw -ErrorAction Stop } catch { $t = $last }
  if ($t -ne $last) {
    Clear-Host
    Write-Host ''
    foreach ($l in ($t -split "`n")) {
      if ($l -match 'GO!') { Write-Host $l -ForegroundColor Black -BackgroundColor Green }
      elseif ($l -match 'ABORT|OVER') { Write-Host $l -ForegroundColor White -BackgroundColor Red }
      else { Write-Host $l -ForegroundColor Yellow }
    }
    $last = $t
  }
  Start-Sleep -Milliseconds 150
}
