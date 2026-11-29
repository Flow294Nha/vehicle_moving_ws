# 把仓库同步到 Jetson —— Windows 原生版（不需要 WSL / Git Bash）。
# 用 Windows 自带的 OpenSSH + bsdtar(tar.exe) 打包流，语义等价于 rsync --delete。
#
# 用法：
#   .\scripts\sync_to_jetson.ps1
#   .\scripts\sync_to_jetson.ps1 -Jetson jetson@10.0.0.7 -Dest '~/robot_ws'
param(
    [string]$Jetson = $(if ($env:JETSON_HOST) { $env:JETSON_HOST } else { "jetson@192.168.1.50" }),
    [string]$Dest   = $(if ($env:JETSON_DEST) { $env:JETSON_DEST } else { "~/robot_ws" })
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    if (-not (Get-Command tar.exe -ErrorAction SilentlyContinue)) {
        throw "找不到 tar.exe。Windows 10 1803+ 自带；请在 设置 > 应用 > 可选功能 里安装，或改用 Git Bash 跑 sync_to_jetson.sh"
    }

    Write-Host ">>> $root  ->  $Jetson`:$Dest"

    # 远端先建目录；同时清掉源码区，避免删除的文件残留
    ssh $Jetson "mkdir -p $Dest && rm -rf $Dest/ros2_ws/src $Dest/scripts $Dest/docs"

    tar -czf - `
        --exclude=build --exclude=install --exclude=log `
        --exclude=.git --exclude=__pycache__ --exclude=.pytest_cache `
        --exclude=.venv --exclude=local `
        . | ssh $Jetson "tar -xzf - -C $Dest"

    if ($LASTEXITCODE -ne 0) { throw "tar 传输失败（退出码 $LASTEXITCODE）" }
    Write-Host ">>> 完成。接着跑：bash scripts/remote_build.sh（或 ssh 上去手动 colcon build）"
}
finally {
    Pop-Location
}
