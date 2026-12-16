# verify.ps1 —— liikesim-rs 快速健康检查 / 验收演示（现场排障用）
#
# 做的事：检查端口空闲 → 无窗启动 liikesim-rs serve（剔除继承的 LS_*）→ 等端口就绪 →
#         跑训练程序 main.py --mode baseline 1 回合（默认仿真 60 s / 预热 30 s）→
#         断言 status=complete、episodes=1 → 收尾停服并复核端口释放。
#
# 退出码：0 全过 / 1 训练程序失败或断言失败（日志见输出目录）/ 2 环境或用法错误。
# 用法：
#   powershell -ExecutionPolicy Bypass -File tools\verify.ps1
#   powershell -ExecutionPolicy Bypass -File tools\verify.ps1 -Out runs\verify -Port 7104
param(
  [string]$Root = 'D:\Desktop\ai-course\liikesim-rs',
  [string]$Net = 'D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml',
  [string]$Python = 'D:\Desktop\ai-course\venv38\Scripts\python.exe',
  [string]$Trainer = 'D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\main.py',
  [string]$SimulatorDir = 'D:\Desktop\ai-course',
  [string]$Exe = '',
  [int]$Port = 7104,
  [string]$Out = '',
  [double]$MaxSimTime = 60,
  [double]$Preheat = 30,
  [double]$CtrPeriod = 30,
  [int]$TimeoutSec = 120
)

$ErrorActionPreference = 'Stop'
if (-not $Exe) { $Exe = Join-Path $Root 'target\release\liikesim-rs.exe' }
foreach ($pair in @(@('exe', $Exe), @('net', $Net), @('python', $Python), @('trainer', $Trainer), @('simulator_dir', $SimulatorDir))) {
  if (-not (Test-Path -LiteralPath $pair[1])) {
    Write-Error "[ERROR] --$($pair[0]) 不存在: $($pair[1])"
    exit 2
  }
}
if (-not $Out) {
  $Out = Join-Path ([IO.Path]::GetTempPath()) ("liikesim_verify_" + (Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
}
New-Item -ItemType Directory -Force -Path $Out | Out-Null
$Out = (Resolve-Path -LiteralPath $Out).Path
$srvOut = Join-Path $Out 'serve.out.log'
$srvErr = Join-Path $Out 'serve.err.log'
$trainerLog = Join-Path $Out 'trainer.log'

function Test-PortOpen([int]$p) {
  $c = New-Object Net.Sockets.TcpClient
  try { $c.Connect('127.0.0.1', $p); return $true }
  catch { return $false }
  finally { $c.Close() }
}

if (Test-PortOpen $Port) {
  Write-Error "[ERROR] 端口 $Port 已被占用；请先停掉旧服务或换 -Port"
  exit 2
}

$lsSaved = @{}
Get-ChildItem Env: | Where-Object { $_.Name -like 'LS_*' } | ForEach-Object {
  $lsSaved[$_.Name] = $_.Value
  Remove-Item "Env:$($_.Name)" -ErrorAction SilentlyContinue
}
$server = $null
$trainerCode = $null
$beforeStatus = @()
if (Test-Path -LiteralPath $Out) {
  $beforeStatus = @(Get-ChildItem -LiteralPath $Out -Recurse -Filter 'status.json' -ErrorAction SilentlyContinue | ForEach-Object { $_.FullName })
}

try {
  $server = Start-Process -FilePath $Exe -WorkingDirectory $Root `
    -ArgumentList @('serve', '--net', $Net, '--dt', '0.1', '--port', "$Port") `
    -RedirectStandardOutput $srvOut -RedirectStandardError $srvErr -WindowStyle Hidden -PassThru
  $ready = $false
  for ($i = 0; $i -lt 40; $i++) {
    if ($server.HasExited) { break }
    if (Test-PortOpen $Port) { $ready = $true; break }
    Start-Sleep -Milliseconds 250
  }
  if (-not $ready) {
    Write-Error "[ERROR] serve 未在 10 s 内监听 $Port（日志: $srvOut / $srvErr）"
    exit 2
  }

  Push-Location (Split-Path -Parent $Trainer)
  try {
    & $Python -u $Trainer --mode baseline --net $Net --baseline_speed_limit 108 `
      --max_sim_time $MaxSimTime --preheat $Preheat --ctr_period $CtrPeriod `
      --max_episode 1 --simulator_dir $SimulatorDir --socket_port $Port --output $Out *> $trainerLog
    $trainerCode = $LASTEXITCODE
  } finally {
    Pop-Location
  }
} finally {
  if ($server -and -not $server.HasExited) {
    Stop-Process -Id $server.Id -Force -ErrorAction SilentlyContinue
    try { $server.WaitForExit(5000) | Out-Null } catch { }
  }
  foreach ($name in $lsSaved.Keys) { Set-Item -Path "Env:$name" -Value $lsSaved[$name] }
}

$errors = @()
if ($trainerCode -ne 0) { $errors += "main.py exit=$trainerCode（日志: $trainerLog）" }
for ($i = 0; $i -lt 20 -and (Test-PortOpen $Port); $i++) { Start-Sleep -Milliseconds 100 }
if (Test-PortOpen $Port) { $errors += "收尾后端口 $Port 仍可连接（残留服务）" }

$newStatus = @(Get-ChildItem -LiteralPath $Out -Recurse -Filter 'status.json' -ErrorAction SilentlyContinue |
  Where-Object { $beforeStatus -notcontains $_.FullName } |
  Sort-Object LastWriteTime -Descending)
if ($newStatus.Count -eq 0) {
  $errors += "找不到新生成的 status.json（out=$Out）"
} else {
  $status = Get-Content -LiteralPath $newStatus[0].FullName -Raw -Encoding UTF8 | ConvertFrom-Json
  if ($status.status -ne 'complete') { $errors += "status=$($status.status) != complete" }
  if ($status.episodes -ne 1 -or $status.episodes_total -ne 1) {
    $errors += "episodes=$($status.episodes)/$($status.episodes_total) != 1/1"
  }
}

if ($errors.Count -gt 0) {
  foreach ($e in $errors) { Write-Output "[FAIL] $e" }
  Write-Output "日志目录: $Out"
  if (Test-Path -LiteralPath $trainerLog) {
    Write-Output '--- trainer.log 末尾 ---'
    Get-Content -LiteralPath $trainerLog -Tail 8 -Encoding UTF8
  }
  exit 1
}
Write-Output "[PASS] 健康检查通过（port=$Port, out=$Out）"
exit 0