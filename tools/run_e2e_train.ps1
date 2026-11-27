# 第 6 轮：`--mode train` 端到端验证（此前只验过 baseline）
# 用法：启动 liikesim-rs serve(7021) → main.py --mode train --max_episode 1 → 收尾停服务
# 参数（全部有默认值，默认行为与第 6 轮脚本逐字等价）：
#   -Root        构建根（含 target\release\liikesim-rs.exe）；在 worktree 里跑时指向 worktree
#   -Out         产物目录（默认 <Root>\runs\r6\e2e_train）
#   -Mode        main.py 的 --mode（train / baseline / random / fixed）
#   -MaxEpisode  --max_episode（默认 1）
#   -Port        服务端口（默认 7021）
param(
  [string]$Root = 'D:\Desktop\ai-course\liikesim-rs',
  [string]$Out = '',
  [string]$Mode = 'train',
  [int]$MaxEpisode = 1,
  [int]$Port = 7021
)
$ErrorActionPreference = 'Stop'
$root = $Root
$net  = 'D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml'
$py   = 'D:\Desktop\ai-course\venv38\Scripts\python.exe'
$port = $Port
$out  = if ($Out) { $Out } else { Join-Path $root 'runs\r6\e2e_train' }
# 日志名：train 模式仍叫 train.log（第 6 轮脚本与工单产物名不变），其它模式带后缀避免互相覆盖
$log  = if ($Mode -eq 'train') { 'train.log' } else { "train_$Mode.log" }

New-Item -ItemType Directory -Force $out | Out-Null
Get-Process liikesim-rs -ErrorAction SilentlyContinue | Stop-Process -Force
Start-Sleep -Milliseconds 500
Start-Process -FilePath (Join-Path $root 'target\release\liikesim-rs.exe') `
  -ArgumentList @('serve','--net',$net,'--dt','0.1','--port',"$port") `
  -RedirectStandardOutput (Join-Path $out 'srv.log') -WindowStyle Hidden
# 等端口就绪
$ok = $false
for ($i = 0; $i -lt 40; $i++) {
  try {
    $c = New-Object Net.Sockets.TcpClient
    $c.Connect('127.0.0.1', $port); $c.Close(); $ok = $true; break
  } catch { Start-Sleep -Milliseconds 250 }
}
if (-not $ok) { throw "serve 未在 $port 就绪" }

Push-Location 'D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序'
try {
  & $py -u main.py --mode $Mode --net $net --baseline_speed_limit 108 --max_sim_time 3600 `
    --preheat 180 --ctr_period 30 --max_episode $MaxEpisode --simulator_dir D:\Desktop\ai-course `
    --socket_port $port --output $out *>&1 | Tee-Object -FilePath (Join-Path $out $log)
  $code = $LASTEXITCODE
} finally {
  Pop-Location
  Get-Process liikesim-rs -ErrorAction SilentlyContinue | Stop-Process -Force
}
Write-Output "exit=$code"
exit $code
