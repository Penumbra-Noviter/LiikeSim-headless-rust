@echo off
REM 安装 pre-commit 钩子（.git/hooks 不入库，换机器/重 clone 后必须重跑本脚本）。
REM 钩子体在 scripts/pre-commit.sh（入库、可 review、可 diff），本脚本只做复制。
setlocal

set "ROOT=%~dp0.."
pushd "%ROOT%" || (echo [install-hooks] 找不到仓库根 & exit /b 1)

if not exist "scripts\pre-commit.sh" (
    echo [install-hooks] 缺少 scripts\pre-commit.sh
    popd & exit /b 1
)
if not exist ".git\hooks" (
    echo [install-hooks] 不是 git 仓库（缺 .git\hooks），先 git init
    popd & exit /b 1
)

copy /Y "scripts\pre-commit.sh" ".git\hooks\pre-commit" >nul
if errorlevel 1 (
    echo [install-hooks] 复制失败
    popd & exit /b 1
)

echo [install-hooks] 已安装 .git\hooks\pre-commit
echo [install-hooks] 自测：sh .git/hooks/pre-commit   （应 exit 0）
popd
endlocal
