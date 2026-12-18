# package_dist.ps1 —— 一键打包交付产物到 dist\（二进制 + 必要文档 → 单个 zip）
#
# 用法（在仓库任意位置执行均可）：
#   pwsh -File scripts\package_dist.ps1              # cargo build --release → 打包 → 校验 zip
#   pwsh -File scripts\package_dist.ps1 -SkipBuild   # 跳过编译，直接用现有 target\release\liikesim-rs.exe
#
# 产物（dist\）：
#   liikesim-rs-<版本>-win64.zip    交付压缩包（内含同名根目录）
#   使用说明.md                     与 zip 内同名文件一致的副本（不解压即可阅读）
#   SHA256SUMS.txt                  zip 与 zip 内 liikesim-rs.exe 的 SHA256
#
# 退出码：0 成功 / 1 打包或校验失败（输入缺失、编译失败、zip 内容或哈希不符）。
param(
  [switch]$SkipBuild,
  [string]$Version = '0.2.0'
)

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression
Add-Type -AssemblyName System.IO.Compression.FileSystem

$root    = Split-Path -Parent $PSScriptRoot
$dist    = Join-Path $root 'dist'
$exeSrc  = Join-Path $root 'target\release\liikesim-rs.exe'
$usageMd = Join-Path $root 'scripts\dist_usage.md'
$pkgName = "liikesim-rs-$Version-win64"

# 包内固定的 (来源, 包内相对路径) 清单
$files = @(
  @{ Src = $exeSrc;                                                    Dest = 'liikesim-rs.exe' },
  @{ Src = $usageMd;                                                   Dest = '使用说明.md' },
  @{ Src = (Join-Path $root 'README.md');                              Dest = 'docs\README.md' },
  @{ Src = (Join-Path $root 'PROJECT_REFERENCE.md');                   Dest = 'docs\PROJECT_REFERENCE.md' },
  @{ Src = (Join-Path $root 'CODE_WIKI.md');                           Dest = 'docs\CODE_WIKI.md' },
  @{ Src = (Join-Path $root 'wiki\socket-api.md');                     Dest = 'docs\wiki\socket-api.md' },
  @{ Src = (Join-Path $root 'wiki\reverse-map.md');                    Dest = 'docs\wiki\reverse-map.md' },
  @{ Src = (Join-Path $root 'scripts\start_sim.vbs');                  Dest = 'scripts\start_sim.vbs' },
  @{ Src = (Join-Path $root 'scripts\stop_sim.vbs');                   Dest = 'scripts\stop_sim.vbs' }
)

# ---- 1. 编译（默认执行）----
if (-not $SkipBuild) {
  Write-Host "[1/4] cargo build --release --locked ..."
  Push-Location $root
  try {
    & cargo build --release --locked
    if ($LASTEXITCODE -ne 0) { throw "cargo build --release --locked 失败（exit $LASTEXITCODE）" }
  } finally { Pop-Location }
} else {
  Write-Host "[1/4] 跳过编译（-SkipBuild）"
}

foreach ($f in $files) {
  if (-not (Test-Path -LiteralPath $f.Src -PathType Leaf)) { throw "缺少打包输入: $($f.Src)" }
}
New-Item -ItemType Directory -Force -Path $dist | Out-Null

# ---- 2. 暂存到临时目录（不污染工作区）----
Write-Host "[2/4] 暂存 $pkgName ..."
$stage = Join-Path ([IO.Path]::GetTempPath()) ("liikesim-dist-" + [guid]::NewGuid().ToString('N'))
$pkgDir = Join-Path $stage $pkgName
try {
  New-Item -ItemType Directory -Force -Path $pkgDir | Out-Null
  foreach ($f in $files) {
    $dest = Join-Path $pkgDir $f.Dest
    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $dest) | Out-Null
    Copy-Item -LiteralPath $f.Src -Destination $dest
  }
  # 收件人没有开发机的逆向事实源目录：包内 markdown 里的本机路径统一改成逻辑前缀 <RS>
  # （reverse-map.md 例外：它是 <RS> ↔ 本机路径映射的唯一出处）
  $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
  $rewritten = 0
  Get-ChildItem -LiteralPath $pkgDir -Recurse -Filter *.md -File | ForEach-Object {
    if ($_.Name -eq 'reverse-map.md') { return }
    $t = [IO.File]::ReadAllText($_.FullName)
    if ($t.Contains('F:\rs')) {
      $rewritten += ([regex]::Matches($t, [regex]::Escape('F:\rs'))).Count
      [IO.File]::WriteAllText($_.FullName, $t.Replace('F:\rs', '<RS>'), $utf8NoBom)
    }
  }
  if ($rewritten -gt 0) { Write-Host "  已将包内文档的 $rewritten 处本机路径改写为 <RS>" }

  # BUILD_INFO.txt
  $exeInfo = Get-Item -LiteralPath (Join-Path $pkgDir 'liikesim-rs.exe')
  $exeSha  = (Get-FileHash -LiteralPath $exeInfo.FullName -Algorithm SHA256).Hash
  $commit  = (& git -C $root rev-parse HEAD 2>$null | Select-Object -First 1)
  if (-not $commit) { $commit = '(未知：无 git 信息)' }
  $dirty = (& git -C $root status --porcelain --untracked-files=no 2>$null)
  $state = if ($dirty) { '工作区已跟踪文件有未提交改动' } else { '干净' }
  $rustc = (& rustc -V 2>$null | Select-Object -First 1)
  $info = @(
    'liikesim-rs 交付包'
    "版本: $Version"
    '平台: windows-x64 (x86_64-pc-windows-msvc)'
    "打包时间(本地): $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss zzz')"
    "git commit: $commit（$state）"
    "rustc: $rustc"
    "liikesim-rs.exe: $($exeInfo.Length) bytes"
    "liikesim-rs.exe SHA256: $exeSha"
  ) -join "`r`n"
  Set-Content -LiteralPath (Join-Path $pkgDir 'BUILD_INFO.txt') -Value $info -Encoding utf8

  # 包内 SHA256SUMS.txt（列出除自身外的全部文件）
  $lines = Get-ChildItem -LiteralPath $pkgDir -Recurse -File |
    Where-Object { $_.Name -ne 'SHA256SUMS.txt' } |
    Sort-Object FullName |
    ForEach-Object {
      $rel = $_.FullName.Substring($pkgDir.Length + 1).Replace('\', '/')
      "$((Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash.ToLower())  $rel"
    }
  Set-Content -LiteralPath (Join-Path $pkgDir 'SHA256SUMS.txt') -Value $lines -Encoding utf8
  $expectedCount = @($lines).Count + 1   # + SHA256SUMS.txt 自身

  # ---- 3. 压缩为单个 zip（UTF-8 文件名，保证中文条目可读）----
  Write-Host "[3/4] 压缩 zip ..."
  $zip = Join-Path $dist ($pkgName + '.zip')
  if (Test-Path -LiteralPath $zip) { Remove-Item -LiteralPath $zip -Force }   # 本脚本自己的产物，覆盖
  # 从包目录本身压缩并带顶层目录（zip 根 = liikesim-rs-<版本>-win64\，解压不散落）
  [System.IO.Compression.ZipFile]::CreateFromDirectory(
    $pkgDir, $zip, [System.IO.Compression.CompressionLevel]::Optimal, $true, [Text.Encoding]::UTF8)

  # ---- 4. 校验 zip 内容与哈希 ----
  Write-Host "[4/4] 校验 zip ..."
  $z = [System.IO.Compression.ZipFile]::OpenRead($zip)
  try {
    $entries = @($z.Entries)
    if ($entries.Count -ne $expectedCount) {
      throw "zip 条目数不符：期望 $expectedCount，实际 $($entries.Count)"
    }
    $exeEntry = $entries | Where-Object { $_.FullName -eq "$pkgName/liikesim-rs.exe" }
    if (-not $exeEntry) { throw "zip 内找不到 $pkgName/liikesim-rs.exe" }
    $sha = [Security.Cryptography.SHA256]::Create()
    $es  = $exeEntry.Open()
    try { $zipExeSha = ([BitConverter]::ToString($sha.ComputeHash($es))).Replace('-', '') }
    finally { $es.Dispose(); $sha.Dispose() }
    if ($zipExeSha -ne (Get-FileHash -LiteralPath $exeSrc -Algorithm SHA256).Hash) {
      throw "zip 内 liikesim-rs.exe 的 SHA256 与源文件不一致"
    }
  } finally { $z.Dispose() }

  # dist/ 附带副本：使用说明.md 与 SHA256SUMS.txt
  Copy-Item -LiteralPath $usageMd -Destination (Join-Path $dist '使用说明.md') -Force
  $zipSha = (Get-FileHash -LiteralPath $zip -Algorithm SHA256).Hash.ToLower()
  $sumText = @(
    "zip:  $zipSha  $([IO.Path]::GetFileName($zip)) ($([math]::Round((Get-Item -LiteralPath $zip).Length / 1MB, 2)) MB)"
    "exe:  $($exeSha.ToLower())  $pkgName/liikesim-rs.exe (zip 内)"
  ) -join "`r`n"
  Set-Content -LiteralPath (Join-Path $dist 'SHA256SUMS.txt') -Value $sumText -Encoding utf8

  Write-Host ""
  Write-Host "完成：$zip"
  Write-Host "  zip: $zipSha"
  Write-Host "  exe: $($exeSha.ToLower()) ($($exeInfo.Length) bytes)"
  Write-Host "  条目数: $expectedCount（已校验 exe 哈希与源文件一致）"
} finally {
  if (Test-Path -LiteralPath $stage) { Remove-Item -LiteralPath $stage -Recurse -Force }
}