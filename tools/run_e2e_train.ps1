# 第 6 轮：`--mode train` 端到端验证（此前只验过 baseline）
# 用法：启动 liikesim-rs serve(7021) → main.py --mode train --max_episode 1 → 收尾停服务
$ErrorActionPreference = 'Stop'
$root = 'D:\Desktop\ai-course\liikesim-rs'
$net  = 'D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml'
$py   = 'D:\Desktop\ai-course\venv38\Scripts\python.exe'
$port = 7021
$out  = Join-Path $root 'runs\r6\e2e_train'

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
if (-not $ok) { throw "serve 未在 7021 就绪" }

Push-Location 'D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序'
try {
  & $py -u main.py --mode train --net $net --baseline_speed_limit 108 --max_sim_time 3600 `
    --preheat 180 --ctr_period 30 --max_episode 1 --simulator_dir D:\Desktop\ai-course `
    --socket_port $port --output $out *>&1 | Tee-Object -FilePath (Join-Path $out 'train.log')
  $code = $LASTEXITCODE
} finally {
  Pop-Location
  Get-Process liikesim-rs -ErrorAction SilentlyContinue | Stop-Process -Force
}
Write-Output "exit=$code"
