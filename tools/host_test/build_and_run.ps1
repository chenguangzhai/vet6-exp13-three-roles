# S5 宿主桩回归测试：用桌面 gcc 编译工程真实逻辑模块并运行全部用例
#
# 用法：
#   pwsh -File tools\host_test\build_and_run.ps1
# 退出码：0 = 全部通过；1 = 有编译/运行失败
#
# 说明：只读工程源码（Application/ Core/ Drivers/），产物全部落在
#       tools/host_test/build/ 下，不碰固件构建目录 build/Debug。

[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'

$Gcc = 'D:\mingw64\bin\gcc.exe'
if (-not (Test-Path $Gcc))
{
    Write-Host "ERROR: gcc not found: $Gcc"
    exit 1
}

$HostTest = $PSScriptRoot
$Proj     = (Resolve-Path (Join-Path $HostTest '..\..')).Path
$Stubs    = Join-Path $HostTest 'stubs'
$Tests    = Join-Path $HostTest 'tests'
$ObjDir   = Join-Path $HostTest 'build\obj'
$BinDir   = Join-Path $HostTest 'build\bin'

New-Item -ItemType Directory -Force -Path $ObjDir, $BinDir | Out-Null

# 注意顺序：stubs 必须排在真实 Board 目录之前，才能用替身 HAL/main.h
$Includes = @(
    "-I$Stubs",
    "-I$Proj\Application\BSP\Board",
    "-I$Proj\Application\Middle\Json",
    "-I$Proj\Application\Middle\Modbus",
    "-I$Proj\Application\BSP\Uart",
    "-I$Proj\ThirdParty\cJSON"
)
$CFlags = @('-std=c11', '-O1', '-g', '-Wall')

function Compile-One
{
    param([string]$Source, [string]$ObjectName)

    $obj = Join-Path $ObjDir $ObjectName
    $argv = @($CFlags) + $Includes + @('-c', $Source, '-o', $obj)
    Write-Host "CC  $Source"
    & $Gcc @argv
    if ($LASTEXITCODE -ne 0)
    {
        throw "compile failed: $Source"
    }
    return $obj
}

Write-Host '==== COMPILE (real project sources + host stubs) ===='

$ObjStub   = Compile-One (Join-Path $Stubs 'stub_hal.c')                          'stub_hal.o'
$ObjBoard  = Compile-One (Join-Path $Proj 'Application\BSP\Board\board.c')        'board.o'
$ObjJson   = Compile-One (Join-Path $Proj 'Application\Middle\Json\json_util.c')  'json_util.o'
$ObjCJSON  = Compile-One (Join-Path $Proj 'ThirdParty\cJSON\cJSON.c')             'cJSON.o'
$ObjModbus = Compile-One (Join-Path $Proj 'Application\Middle\Modbus\modbus_rtu.c') 'modbus_rtu.o'

$suites = @(
    @{ Name = 'test_fmt';    Source = Join-Path $Tests 'test_fmt.c';
       Objects = @($ObjBoard, $ObjStub) },
    @{ Name = 'test_json';   Source = Join-Path $Tests 'test_json.c';
       Objects = @($ObjJson, $ObjCJSON, $ObjStub) },
    @{ Name = 'test_modbus'; Source = Join-Path $Tests 'test_modbus.c';
       Objects = @($ObjModbus, $ObjBoard, $ObjStub) },
    @{ Name = 'test_chars';  Source = Join-Path $Tests 'test_chars.c';
       Objects = @($ObjBoard, $ObjStub) }
)

foreach ($s in $suites)
{
    $s.Obj = Compile-One $s.Source ($s.Name + '.o')
}

Write-Host ''
Write-Host '==== RUN ===='

$allPass = $true
$rows = @()
$totalPass = 0
$totalChecks = 0

foreach ($s in $suites)
{
    $exe = Join-Path $BinDir ($s.Name + '.exe')
    $linkArgv = @($s.Obj) + $s.Objects + @('-o', $exe, '-lm')
    Write-Host "LD  $($s.Name).exe"
    & $Gcc @linkArgv
    if ($LASTEXITCODE -ne 0)
    {
        throw "link failed: $($s.Name)"
    }

    Write-Host ''
    Write-Host "---- $($s.Name) ----"
    $lines = & $exe 2>&1
    $code = $LASTEXITCODE
    foreach ($line in $lines)
    {
        Write-Host $line
    }

    $resultLine = $lines | Where-Object { $_ -match '^RESULT\s+(\S+)\s+(PASS|FAIL)\s+(\d+)\s+(\d+)$' } |
                  Select-Object -Last 1
    if ($null -eq $resultLine)
    {
        $allPass = $false
        $rows += [pscustomobject]@{ Suite = $s.Name; Status = 'FAIL'; Pass = 0; Total = 0 }
        continue
    }

    $null = $resultLine -match '^RESULT\s+(\S+)\s+(PASS|FAIL)\s+(\d+)\s+(\d+)$'
    $status = $Matches[2]
    $p = [int]$Matches[3]
    $t = [int]$Matches[4]
    $totalPass += $p
    $totalChecks += $t
    if (($status -ne 'PASS') -or ($code -ne 0))
    {
        $allPass = $false
    }
    $rows += [pscustomobject]@{ Suite = $s.Name; Status = $status; Pass = $p; Total = $t }
}

Write-Host ''
Write-Host '==== SUMMARY ===='
foreach ($r in $rows)
{
    Write-Host ("{0,-12} {1,-4} {2}/{3}" -f $r.Suite, $r.Status, $r.Pass, $r.Total)
}
if ($allPass)
{
    Write-Host ("TOTAL        PASS {0}/{1}" -f $totalPass, $totalChecks)
    Write-Host 'PASS'
    exit 0
}
else
{
    Write-Host ("TOTAL        FAIL {0}/{1} checks passed" -f $totalPass, $totalChecks)
    Write-Host 'FAIL'
    exit 1
}
