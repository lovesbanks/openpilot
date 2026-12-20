# K9 주행기록 노트북 자동 저장 + 깃허브 보관 (2026-12-20 보관 기능판)
# 1) 콤마가 깃허브 릴리스 drivelogs(받은편지함)에 올린 파일을 노트북 폴더로 내려받습니다(원본 그대로).
# 2) 노트북 폴더의 모든 파일을 보관용 릴리스 logarchive-01, 02 ...에 한 번씩 올립니다(릴리스는 저장소 용량에 안 들어감, 릴리스 하나에 900개까지).
# 3) 보관 릴리스에 같은 크기로 올라간 것이 확인된 파일만 drivelogs에서 지웁니다. 노트북 파일과 보관 릴리스 파일은 절대 지우지 않습니다.
$ErrorActionPreference = 'Stop'
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
$base = Join-Path $env:LOCALAPPDATA 'K9DriveLogSync'
$cfg = Get-Content (Join-Path $base 'config.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$log = Join-Path $base 'log.txt'
$MAX_PER_RELEASE = 900
$MAX_UPLOAD_PER_RUN = 60
function Log($m) { $l = (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + ' ' + $m; Add-Content -Path $log -Value $l -Encoding UTF8 }
try {
  if ((Test-Path $log) -and (Get-Item $log).Length -gt 1MB) { Remove-Item $log }
  $sec = (Get-Content (Join-Path $base 'token.dat') -Raw).Trim() | ConvertTo-SecureString
  $tok = [Runtime.InteropServices.Marshal]::PtrToStringBSTR([Runtime.InteropServices.Marshal]::SecureStringToBSTR($sec))
  $h = @{ Authorization = "Bearer $tok"; 'X-GitHub-Api-Version' = '2022-11-28'; 'User-Agent' = 'k9-drivelog-sync' }
  $hj = $h + @{ Accept = 'application/vnd.github+json' }
  $api = "https://api.github.com/repos/$($cfg.repo)"
  $up = "https://uploads.github.com/repos/$($cfg.repo)"
  $dir = $cfg.folder
  if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }

  function Get-Assets($relId) {
    $all = @(); $page = 1
    while ($page -le 30) {
      $r = Invoke-RestMethod -Uri "$api/releases/$relId/assets?per_page=100&page=$page" -Headers $hj
      $cnt = 0; foreach ($e in $r) { $all += $e; $cnt++ }
      if ($cnt -lt 100) { break }; $page++
    }
    return ,$all
  }

  # --- 1) drivelogs 내려받기 ---
  $rel = $null; $assets = @()
  try { $rel = Invoke-RestMethod -Uri "$api/releases/tags/drivelogs" -Headers $hj; $assets = Get-Assets $rel.id }
  catch { Log ('릴리스 drivelogs 없음 또는 접속 실패: ' + $_.Exception.Message) }
  $new = 0; $skip = 0; $fail = 0
  foreach ($x in $assets) {
    $name = [string]$x.name
    if ($name -notmatch '^[A-Za-z0-9_.\-]+$') { continue }
    if ([string]$x.state -ne 'uploaded') { continue }   # 콤마가 올리다 만 파일(starter)은 건너뜀
    $dst = Join-Path $dir $name
    if ((Test-Path $dst) -and ((Get-Item $dst).Length -eq [int64]$x.size)) { $skip++; continue }
    $part = $dst + '.part'
    try {
      Invoke-WebRequest -Uri "$api/releases/assets/$($x.id)" -Headers ($h + @{ Accept = 'application/octet-stream' }) -OutFile $part -UseBasicParsing
      if ((Get-Item $part).Length -ne [int64]$x.size) { throw ('크기 다름 ' + (Get-Item $part).Length + ' / ' + $x.size) }
      Move-Item -Force $part $dst
      $new++
    } catch { $fail++; Log ("실패 $name : " + $_.Exception.Message); if (Test-Path $part) { Remove-Item $part -Force } }
  }

  # --- 2) 보관 릴리스에 올리기 ---
  $rels = @(); $page = 1
  while ($page -le 10) {
    $r = Invoke-RestMethod -Uri "$api/releases?per_page=100&page=$page" -Headers $hj
    $cnt = 0; foreach ($e in $r) { $rels += $e; $cnt++ }
    if ($cnt -lt 100) { break }; $page++
  }
  $arch = @($rels | Where-Object { [string]$_.tag_name -match '^logarchive-(\d+)$' } | Sort-Object { [int](([string]$_.tag_name) -replace '^logarchive-', '') })
  $archived = @{}; $counts = @{}
  foreach ($a in $arch) {
    $list = Get-Assets $a.id
    $counts[[string]$a.id] = $list.Count
    foreach ($e in $list) { if ([string]$e.state -eq 'uploaded') { $archived[[string]$e.name] = [int64]$e.size } }
  }
  function New-ArchiveRelease($n) {
    $tag = 'logarchive-{0:D2}' -f $n
    $body = @{ tag_name = $tag; name = "K9 주행로그 보관 $('{0:D2}' -f $n)"; body = 'K9 주행로그 영구 보관(지우지 않음). 노트북 자동 저장 프로그램이 올림.'; draft = $false; prerelease = $false } | ConvertTo-Json
    $r = Invoke-RestMethod -Method Post -Uri "$api/releases" -Headers $hj -Body ([Text.Encoding]::UTF8.GetBytes($body)) -ContentType 'application/json'
    Log "보관 릴리스 새로 만듦: $tag"
    return $r
  }
  $cur = $null
  if ($arch.Count -gt 0) { $cur = $arch[-1] }
  $uploaded = 0; $upFail = 0
  $files = @(Get-ChildItem -Path $dir -File | Where-Object { $_.Name -match '^[A-Za-z0-9_.\-]+$' -and $_.Name -notlike '*.part' } | Sort-Object Name)
  foreach ($f in $files) {
    if ($uploaded -ge $MAX_UPLOAD_PER_RUN) { break }
    if ($archived.ContainsKey($f.Name) -and $archived[$f.Name] -eq $f.Length) { continue }
    if ($archived.ContainsKey($f.Name)) { Log "보관본 크기 다름(그대로 둠, 확인 필요): $($f.Name)"; continue }
    if ($null -eq $cur -or $counts[[string]$cur.id] -ge $MAX_PER_RELEASE) {
      $n = 1; if ($null -ne $cur) { $n = [int](([string]$cur.tag_name) -replace '^logarchive-', '') + 1 }
      $cur = New-ArchiveRelease $n; $counts[[string]$cur.id] = 0
    }
    try {
      $r = Invoke-RestMethod -Method Post -Uri "$up/releases/$($cur.id)/assets?name=$([uri]::EscapeDataString($f.Name))" -Headers $h -InFile $f.FullName -ContentType 'application/octet-stream'
      if ([int64]$r.size -ne $f.Length) { throw ('올린 크기 다름 ' + $r.size + ' / ' + $f.Length) }
      $archived[$f.Name] = [int64]$r.size; $counts[[string]$cur.id]++; $uploaded++
    } catch {
      $upFail++; Log ("보관 올리기 실패 $($f.Name) : " + $_.Exception.Message)
      if ($upFail -ge 3) { Log '보관 올리기 실패가 3번 이어져 이번에는 멈춤'; break }
    }
  }
  $left = @($files | Where-Object { -not ($archived.ContainsKey($_.Name) -and $archived[$_.Name] -eq $_.Length) }).Count

  # --- 3) 보관이 확인된 파일만 drivelogs에서 지우기 ---
  $del = 0; $delFail = 0
  foreach ($x in $assets) {
    $name = [string]$x.name
    if ([string]$x.state -ne 'uploaded') { continue }
    if (-not ($archived.ContainsKey($name) -and $archived[$name] -eq [int64]$x.size)) { continue }
    $dst = Join-Path $dir $name
    if (-not ((Test-Path $dst) -and ((Get-Item $dst).Length -eq [int64]$x.size))) { continue }
    try { Invoke-RestMethod -Method Delete -Uri "$api/releases/assets/$($x.id)" -Headers $hj | Out-Null; $del++ }
    catch { $delFail++; Log ("drivelogs 정리 실패 $name : " + $_.Exception.Message); if ($delFail -ge 3) { break } }
  }
  # --- 4) 분석 결과 묶음 올리기 (Claude가 ANALYSIS_UPLOAD 폴더에 넣은 파일 → 릴리스 analysis-results, 받은편지함과 따로) ---
  $resUp = 0
  $resDir = Join-Path (Split-Path -Parent (Split-Path -Parent $dir)) 'ANALYSIS_UPLOAD'
  if (Test-Path $resDir) {
    $rf = @(Get-ChildItem -Path $resDir -File | Where-Object { $_.Name -match '^[A-Za-z0-9_.\-]+$' })
    if ($rf.Count -gt 0) {
      $resRel = $rels | Where-Object { [string]$_.tag_name -eq 'analysis-results' } | Select-Object -First 1
      if ($null -eq $resRel) {
        $body = @{ tag_name = 'analysis-results'; name = 'K9 분석 결과 보관'; body = 'Claude 분석 결과·프로그램 묶음 보관(지우지 않음). 노트북 자동 저장 프로그램이 올림.'; draft = $false; prerelease = $false } | ConvertTo-Json
        $resRel = Invoke-RestMethod -Method Post -Uri "$api/releases" -Headers $hj -Body ([Text.Encoding]::UTF8.GetBytes($body)) -ContentType 'application/json'
        Log '분석 결과 릴리스 새로 만듦: analysis-results'
      }
      $have = @{}; foreach ($e in (Get-Assets $resRel.id)) { if ([string]$e.state -eq 'uploaded') { $have[[string]$e.name] = [int64]$e.size } }
      foreach ($f in $rf) {
        if ($have.ContainsKey($f.Name)) { continue }
        try {
          $r = Invoke-RestMethod -Method Post -Uri "$up/releases/$($resRel.id)/assets?name=$([uri]::EscapeDataString($f.Name))" -Headers $h -InFile $f.FullName -ContentType 'application/octet-stream'
          if ([int64]$r.size -eq $f.Length) { $resUp++ }
        } catch { Log ("분석 결과 올리기 실패 $($f.Name) : " + $_.Exception.Message); break }
      }
    }
  }
  Log "분석 결과 새로 올림 $resUp"
  Log "drivelogs $($assets.Count)개: 새로 저장 $new, 이미 있음 $skip, 실패 $fail | 보관 새로 올림 $uploaded (실패 $upFail, 남은 것 $left) | drivelogs에서 정리 $del (실패 $delFail) -> $dir"
} catch { $ii = $_.InvocationInfo; Log ('오류: ' + $_.Exception.Message + ' | 줄 ' + $ii.ScriptLineNumber + ': ' + ([string]$ii.Line).Trim()) }
