<#
  S0 基线：三角色构建 + 体积/警告记录
  用法（在 VET6_Project 根目录）：
      pwsh -File tools\audit\build_matrix.ps1
  输出：
      tools/audit/out/build-matrix.md   三角色 compiled/link/warnings/text/data/bss
      tools/audit/out/logs/<role>.log   每次构建原始输出
  顺序执行（build_headless.py --clean 会清对象目录，不能并行）。
#>
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
Set-Location $root
$outDir = Join-Path $PSScriptRoot 'out'
$logDir = Join-Path $outDir 'logs'
New-Item -ItemType Directory -Force -Path $logDir | Out-Null

$roles = @(
    @{ Name = 'node1';   Defs = @() },
    @{ Name = 'node2';   Defs = @('APP_ROLE_NODE1=0', 'APP_ROLE_NODE2=1') },
    @{ Name = 'gateway'; Defs = @('APP_ROLE_NODE1=0', 'APP_ROLE_GATEWAY=1') }
)

$rows = @()
foreach ($r in $roles) {
    $args = @('tools\build_headless.py', '--clean')
    foreach ($d in $r.Defs) { $args += @('--define', $d) }
    Write-Host "=== build $($r.Name) ==="
    $log = Join-Path $logDir ("{0}.log" -f $r.Name)
    $lines = & python @args 2>&1 | ForEach-Object { "$_" }
    $lines | Set-Content -Encoding utf8 $log
    $text = $lines -join "`n"

    $compiled = if ($text -match 'compiled (\d+)/(\d+)') { "$($Matches[1])/$($Matches[2])" } else { '?' }
    $link     = if ($text -match 'link rc=(\d+)') { $Matches[1] } else { '?' }
    $warn     = if ($text -match 'warnings: (\d+)') { [int]$Matches[1] } else { 0 }
    $size     = $null
    foreach ($l in $lines) {
        if ($l -match '^\s*(\d+)\s+(\d+)\s+(\d+)\s+\d+\s+[0-9a-fA-F]+\s+.*VET6_Project\.elf') {
            $size = @{ text = [int]$Matches[1]; data = [int]$Matches[2]; bss = [int]$Matches[3] }
        }
    }
    $rows += [pscustomobject]@{
        role = $r.Name; compiled = $compiled; link_rc = $link; warnings = $warn
        text = if ($size) { $size.text } else { $null }
        data = if ($size) { $size.data } else { $null }
        bss  = if ($size) { $size.bss }  else { $null }
    }
    Write-Host ("  compiled={0} link={1} warnings={2} text={3} bss={4}" -f $compiled, $link, $warn, $size.text, $size.bss)
}

$md = @()
$md += "# 三角色构建基线（自动生成 $(Get-Date -Format 'yyyy-MM-dd HH:mm')）"
$md += ""
$md += "| 角色 | compiled | link rc | warnings | text (B) | data (B) | bss (B) |"
$md += "|---|---|---|---|---|---|---|"
foreach ($row in $rows) {
    $md += ("| {0} | {1} | {2} | {3} | {4} | {5} | {6} |" -f $row.role, $row.compiled, $row.link_rc, $row.warnings, $row.text, $row.data, $row.bss)
}
$md += ""
$md += '原始日志：`tools/audit/out/logs/<role>.log`'
$md | Set-Content -Encoding utf8 (Join-Path $outDir 'build-matrix.md')

Write-Host ""
Write-Host "结果: tools/audit/out/build-matrix.md"
$rows | Format-Table -AutoSize | Out-String | Write-Host
