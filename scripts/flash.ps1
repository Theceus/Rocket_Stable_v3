<#
.SYNOPSIS
    STM32F103 命令行烧录脚本（OpenOCD + ST-Link V2）
.DESCRIPTION
    相当于 Keil 的「Download」：把编译好的 ELF 经 ST-Link 写入 Flash，校验后复位运行。
    在 CLion 里调试请用自带的「OpenOCD Download & Run」配置（见 README.md）。
.EXAMPLE
    .\scripts\flash.ps1
    .\scripts\flash.ps1 -Elf build\release\firmware.elf
#>
param(
    [string]$Elf
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot

# 1. 找固件 ELF（默认依次找 build/debug、build/release）
if (-not $Elf) {
    $candidates = @(
        (Join-Path $projectRoot 'build\debug\firmware.elf'),
        (Join-Path $projectRoot 'build\release\firmware.elf')
    ) | Where-Object { Test-Path $_ }
    if (-not $candidates) {
        throw "未找到 firmware.elf，请先构建工程（CLion 里 Build，或命令行：cmake --preset debug 后 cmake --build build/debug）"
    }
    # 坑：只有一个候选时管道输出是标量字符串（非数组），字符串[0]取的是首字符"C"；
    #     用 @() 强制成数组再索引。
    $Elf = @($candidates)[0]
}

# 2. 找 OpenOCD（先 PATH，再常见安装目录）
$openocd = Get-Command openocd -ErrorAction SilentlyContinue
if (-not $openocd) {
    $searchRoots = @(
        "$env:LOCALAPPDATA\Microsoft\WinGet\Packages",
        'C:\Program Files\xpack',
        "$env:LOCALAPPDATA\Programs\xpack"
    )
    foreach ($root in $searchRoots) {
        if (Test-Path $root) {
            $hit = Get-ChildItem $root -Recurse -Depth 4 -Filter 'openocd.exe' -ErrorAction SilentlyContinue |
                   Select-Object -First 1
            if ($hit) { $openocd = $hit; break }
        }
    }
}
if (-not $openocd) {
    throw "未找到 openocd.exe，请安装：winget install xpack-dev-tools.openocd-xpack"
}
$openocdExe = if ($openocd -is [System.IO.FileInfo]) { $openocd.FullName } else { $openocd.Source }

# 3. 烧录：ST-Link V2 + STM32F1（写入 -> 校验 -> 复位运行 -> 退出）
# 坑：-c 参数里不能用嵌套引号（PowerShell 会把内嵌引号的路径弄丢，OpenOCD 只收到残片），
#     且 Tcl 会吃掉反斜杠转义——所以路径统一转成正斜杠、不加引号（路径本身不含空格）。
$elfPath = $Elf -replace '\\', '/'
Write-Host "烧录中: $elfPath" -ForegroundColor Cyan
& $openocdExe -f interface/stlink.cfg -f target/stm32f1x.cfg -c "init; program $elfPath verify; reset run; shutdown"
if ($LASTEXITCODE -ne 0) {
    throw "烧录失败（OpenOCD 退出码 $LASTEXITCODE）。请检查：1) ST-Link 是否插好、驱动是否正常 2) 板子是否供电 3) 固件是否被读保护"
}
Write-Host "烧录完成，芯片已复位运行。" -ForegroundColor Green
