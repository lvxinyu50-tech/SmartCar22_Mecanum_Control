param(
    [switch]$BuildOnly,
    [switch]$Live,
    [ValidateSet('justfloat', 'firewater')]
    [string]$Protocol = 'justfloat',
    [string]$Compiler = ''
)
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    [IO.Directory]::CreateDirectory((Join-Path $PSScriptRoot 'outputs')) | Out-Null
    $log = Join-Path $PSScriptRoot 'outputs/build.log'
    $utf8 = New-Object System.Text.UTF8Encoding($false)
    $writer = [IO.StreamWriter]::new($log, $false, $utf8)
    $writer.AutoFlush = $true
    function Run-Checked([string]$Program, [string[]]$Arguments) {
        $entry = "$Program $($Arguments -join ' ')"
        Write-Host $entry
        $writer.WriteLine($entry)
        & $Program @Arguments 2>&1 | ForEach-Object {
            Write-Host $_
            $writer.WriteLine([string]$_)
        }
        if ($LASTEXITCODE -ne 0) {
            throw "$Program exited with $LASTEXITCODE."
        }
    }
    if (!$Compiler) {
        $Compiler = @('gcc', 'clang') | Where-Object {
            Get-Command $_ -ErrorAction SilentlyContinue
        } | Select-Object -First 1
    }
    if (!$Compiler) { throw 'Install MinGW-w64 GCC or Clang with MinGW headers.' }
    Run-Checked $Compiler @('--version')
    $flags = @('-std=c99', '-O2', '-Wall', '-Wextra', '-Werror',
               '-pedantic', '-Ialgo', '-Ibsp', '-Iapp', '-Isim_pc')
    $core = @(Get-ChildItem algo/*.c | ForEach-Object { "algo/$($_.Name)" })
    $pc = @(Get-ChildItem sim_pc/*.c | ForEach-Object { "sim_pc/$($_.Name)" })
    Run-Checked $Compiler ($flags + $core + @('tests/test_algo.c',
                'tests/test_app.c', 'app/chassis_app.c', '-lm',
                '-o', 'tests/test_algo.exe'))
    Run-Checked $Compiler ($flags + $core + 'app/chassis_app.c' + $pc +
                @('-lws2_32', '-lwinmm', '-lm', '-o', 'sim_pc/mecanum_sim.exe'))
    if ($Live) {
        & .\sim_pc\mecanum_sim.exe --live --proto $Protocol
        if ($LASTEXITCODE -ne 0) { throw 'Live simulation failed.' }
    } elseif (!$BuildOnly) {
        Run-Checked '.\tests\test_algo.exe' @()
        Run-Checked '.\sim_pc\mecanum_sim.exe' @('--headless')
        $python = (Get-Command python -ErrorAction Stop).Source
        Run-Checked $python @('tools/plot_verify.py')
    }
} finally {
    if ($writer) { $writer.Dispose() }
    Pop-Location
}
