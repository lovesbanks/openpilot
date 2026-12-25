# K9 B-CAN 듣기 전용 녹화. 차에 신호를 보내는 명령은 이 파일에 없음.
param([string]$Port = '', [string]$Out = '', [double]$Scale = 1.0, [switch]$NoWait)
$ErrorActionPreference = 'Stop'
$Allowed = @('C','V','Q','A0','M1','O','S3','S4','S5','S6')
$script:sp = $null; $script:w = $null; $script:buf = ''; $script:frames = 0
$script:ids = @{}; $script:q = ''; $script:ver = ''; $script:bad = 0
$clock = [Diagnostics.Stopwatch]::StartNew()

function Say([string]$t, [string]$c = 'White') { Write-Host $t -ForegroundColor $c }
function Send([string]$cmd) {
  if ($Allowed -cnotcontains $cmd) { throw "허용되지 않은 명령: $cmd" }
  $script:sp.Write($cmd + "`r")
}
function Pump([int]$ms) {
  # 받은 글자를 시각과 함께 그대로 저장하고, 개수만 센다
  $end = $clock.ElapsedMilliseconds + $ms
  do {
    $n = $script:sp.BytesToRead
    if ($n -gt 0) {
      $s = $script:sp.ReadExisting()
      $t = $clock.ElapsedMilliseconds
      if ($script:w) { $script:w.Write("$t`t" + $s.Replace("`r", '|').Replace("`n", '') + "`n") }
      $script:buf += $s
      $parts = $script:buf.Split("`r")
      $script:buf = $parts[$parts.Length - 1]
      for ($i = 0; $i -lt $parts.Length - 1; $i++) {
        $l = $parts[$i]
        if ($l.Length -ge 5 -and $l[0] -ceq 't') {
          $script:frames++; $script:ids[$l.Substring(1, 3)] = 1
        } elseif ($l.Length -eq 31 -and $l[0] -ceq 'Q') { $script:q = $l }
        elseif ($l.Contains('github.com')) { $script:ver = $l }
      }
    } else { Start-Sleep -Milliseconds 5 }
  } while ($clock.ElapsedMilliseconds -lt $end)
}
function CheckListen {
  $script:q = ''; Send 'Q'
  for ($i = 0; $i -lt 20 -and $script:q -eq ''; $i++) { Pump 50 }
  if ($script:q -eq '' -or $script:q[1] -cne 'L') { throw '듣기 전용 상태가 확인되지 않아 멈췄습니다.' }
}
function FindPort {
  $found = @(Get-CimInstance Win32_PnPEntity | Where-Object {
    $_.Name -match '\((COM\d+)\)' -and $_.PNPDeviceID -match 'VID_(16D0&PID_117E|AD50&PID_60C4)' })
  if ($found.Count -eq 0) { throw 'CANable이 안 보입니다. USB 케이블과 BOOT 점퍼(빼 두어야 함)를 확인해 주십시오.' }
  if ($found.Count -gt 1) { throw 'CANable이 두 개 이상 꽂혀 있습니다. 하나만 꽂아 주십시오.' }
  [void]($found[0].Name -match '\((COM\d+)\)'); return $Matches[1]
}

$code = 1; $file = ''
try {
  Say 'K9 깜빡이 레버 녹화 (듣기만 합니다. 차에 신호를 보내지 않습니다)' 'Cyan'
  if ($Port -eq '') { $Port = FindPort }
  $script:sp = New-Object System.IO.Ports.SerialPort $Port, 115200
  $script:sp.ReadBufferSize = 1048576; $script:sp.WriteTimeout = 2000
  $script:sp.Encoding = [Text.Encoding]::ASCII
  if (-not $NoWait) { $script:sp.DtrEnable = $true }
  $script:sp.Open()
  Send 'C'; Pump 200; $script:sp.DiscardInBuffer(); $script:buf = ''
  Send 'V'; for ($i = 0; $i -lt 20 -and $script:ver -eq ''; $i++) { Pump 50 }
  if (-not $script:ver.StartsWith('carrot-b1-slcan-2 ')) {
    throw '장치에 당근용 프로그램(carrot-b1-slcan-2)이 없습니다. 공장 프로그램은 듣기만 하는 상태를 보장하지 못해 쓰지 않습니다.'
  }
  if ($Out -eq '') { $Out = Join-Path $PSScriptRoot '녹화파일' }
  [void](New-Item -ItemType Directory -Force -Path $Out)

  $speed = ''
  foreach ($s in @(@('S6','500k'), @('S3','100k'), @('S4','125k'), @('S5','250k'))) {
    Send 'C'; Pump 100
    foreach ($c in @($s[0], 'A0', 'M1', 'O')) { Send $c; Pump 20 }
    CheckListen
    $script:frames = 0; $script:ids = @{}
    Pump 1500
    if ($script:frames -ge 20) { $speed = $s[1]; break }
  }
  if ($speed -eq '') { throw '차 신호가 안 들어옵니다. 시동 상태, High/Low 선이 바뀌지 않았는지, 나사가 조여졌는지 확인해 주십시오.' }
  Say "차 신호를 찾았습니다. 속도 $speed, 신호 종류 $($script:ids.Count)가지" 'Green'
  Say '기어 P, 주차 브레이크, 시동을 켠 상태에서 화면이 시키는 대로만 해 주십시오.' 'Yellow'
  if (-not $NoWait) { [void](Read-Host '준비되면 Enter') }

  $file = Join-Path $Out ('k9_bcan_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.txt')
  $script:w = New-Object IO.StreamWriter($file, $false, (New-Object Text.UTF8Encoding($false)))
  $script:w.Write("#info`tspeed=$speed`tfw=carrot-b1-slcan-2`n")
  $script:sp.DiscardInBuffer(); $script:buf = ''; $script:frames = 0; $script:ids = @{}

  $steps = New-Object Collections.ArrayList
  [void]$steps.Add(@('idle','아무것도 만지지 마십시오',15))
  foreach ($i in 1..3) { [void]$steps.Add(@('left','왼쪽 깜빡이를 끝까지 내리고 그대로',6)); [void]$steps.Add(@('idle','레버를 가운데로',6)) }
  foreach ($i in 1..3) { [void]$steps.Add(@('right','오른쪽 깜빡이를 끝까지 올리고 그대로',6)); [void]$steps.Add(@('idle','레버를 가운데로',6)) }
  foreach ($i in 1..2) { [void]$steps.Add(@('ltap','왼쪽으로 톡 한 번 치고 손 떼기',9)) }
  foreach ($i in 1..2) { [void]$steps.Add(@('rtap','오른쪽으로 톡 한 번 치고 손 떼기',9)) }
  [void]$steps.Add(@('hazard','비상등 켜기',6)); [void]$steps.Add(@('idle','비상등 끄기',8))
  $k = 0
  foreach ($st in $steps) {
    $k++
    if (-not $NoWait) { [Console]::Beep(900, 200) }
    Say ("[{0}/{1}] {2} ({3}초)" -f $k, $steps.Count, $st[1], $st[2]) 'Yellow'
    $script:w.Write("#step`t$($clock.ElapsedMilliseconds)`t$($st[0])`n")
    $before = $script:frames
    Pump ([int]($st[2] * 1000 * $Scale))
    if ($script:frames -eq $before) { throw '녹화 도중 차 신호가 끊겼습니다. 선과 시동 상태를 확인해 주십시오.' }
    CheckListen
  }
  $script:w.Write("#end`t$($clock.ElapsedMilliseconds)`t$($script:frames)`n")
  Say "녹화 끝. 신호 $($script:frames)개, 종류 $($script:ids.Count)가지" 'Green'
  Say "파일: $file" 'Green'
  $code = 0
} catch {
  Say ('멈춤: ' + $_.Exception.Message) 'Red'
} finally {
  if ($script:sp -and $script:sp.IsOpen) { try { Send 'C'; Start-Sleep -Milliseconds 100 } catch {}; try { $script:sp.Close() } catch {} }
  if ($script:w) { $script:w.Dispose() }
}
if (-not $NoWait) { [void](Read-Host '창을 닫으려면 Enter') }
exit $code
