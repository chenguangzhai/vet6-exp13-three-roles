<#
  M1 静态规则扫描（只扫 Application/ + Core/Src，排除 Drivers/Middlewares）
  用法（在 VET6_Project 根目录）：
      pwsh -File tools\audit\scan_m1.ps1
  输出：
      tools/audit/out/m1-hits.txt   命中清单（带文件:行号:内容）
      tools/audit/out/m1-summary.md 分类计数
  判据见《全工程一致性与缺陷审计方案-2026-12-13》第四节 M1。
#>
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
Set-Location $root
$outDir = Join-Path $PSScriptRoot 'out'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

$src = Get-ChildItem -Recurse -Include *.c,*.h Application,Core\Src |
       Where-Object { $_.FullName -notmatch 'Drivers|Middlewares' }

function Rel($p) { $p.FullName.Replace("$root\", '') }

$rules = [ordered]@{
    '1 浮点格式化 %f/%e/%g'       = '(printf|Uart_Printf)\s*\(.*%\s*[0-9.\-+ ]*[fFeEgG]'
    '2 阻塞延时 HAL_Delay/Delay_Ms/Delay_Us' = 'HAL_Delay\s*\(|Delay_Ms\s*\(|Delay_Us\s*\('
    '3 while 循环'                = 'while\s*\('
    '4 非安全字符串 sprintf/strcpy/strcat' = '(?<![A-Za-z0-9_])sprintf\s*\(|(?<![A-Za-z0-9_])strcpy\s*\(|(?<![A-Za-z0-9_])strcat\s*\('
    '5 malloc/free'               = '(?<![A-Za-z0-9_])malloc\s*\(|(?<![A-Za-z0-9_])free\s*\('
    '6 递归嫌疑（函数调自身名）'  = '^(?!\s*(//|\*)).*\b(\w+)\s*\([^;]*\)\s*\{'
}

$all = @()
$summary = [ordered]@{}
foreach ($k in $rules.Keys) {
    $hits = @()
    foreach ($f in $src) {
        $m = Select-String -Path $f.FullName -Pattern $rules[$k] -AllMatches -ErrorAction SilentlyContinue
        foreach ($mm in $m) { $hits += ("{0}:{1}: {2}" -f (Rel $f), $mm.LineNumber, $mm.Line.Trim()) }
    }
    $summary[$k] = $hits.Count
    if ($hits.Count -gt 0) {
        $all += ""
        $all += "===== $k  ($($hits.Count)) ====="
        $all += $hits
    }
}

$all | Set-Content -Encoding utf8 (Join-Path $outDir 'm1-hits.txt')

$md = @()
$md += "# M1 静态扫描汇总（$(Get-Date -Format 'yyyy-MM-dd HH:mm')）"
$md += ""
$md += "| 规则 | 命中数 |"
$md += "|---|---|"
foreach ($k in $summary.Keys) { $md += ("| {0} | {1} |" -f $k, $summary[$k]) }
$md += ""
$md += '明细：`tools/audit/out/m1-hits.txt`'
$md | Set-Content -Encoding utf8 (Join-Path $outDir 'm1-summary.md')

$summary.GetEnumerator() | ForEach-Object { Write-Host ("{0,-46} {1}" -f $_.Key, $_.Value) }
Write-Host ""
Write-Host "明细: tools/audit/out/m1-hits.txt"
