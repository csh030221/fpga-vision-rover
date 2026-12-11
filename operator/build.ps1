# Build the Windows UI and exercise its transmitter without opening a port.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$out = Join-Path $root 'build'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319\csc.exe'
if (-not (Test-Path -LiteralPath $compiler)) {
    throw 'Install the .NET Framework 4.x compiler to build the Windows console.'
}
New-Item -ItemType Directory -Force -Path $out | Out-Null
$sender = Join-Path $PSScriptRoot 'RemoteTx.cs'
$form = Join-Path $PSScriptRoot 'OperatorConsole.cs'
$tests = Join-Path $root 'tests\RemoteTxTests.cs'
$testExe = Join-Path $out 'RemoteTxTests.exe'
$console = Join-Path $out 'OperatorConsole.exe'
& $compiler /nologo /optimize+ /codepage:65001 /target:winexe "/out:$console" /reference:System.Drawing.dll /reference:System.Windows.Forms.dll $sender $form
if ($LASTEXITCODE -ne 0) { throw 'Console compilation failed.' }
& $compiler /nologo /optimize+ /codepage:65001 /target:exe "/out:$testExe" $sender $tests
if ($LASTEXITCODE -ne 0) { throw 'Transmitter test compilation failed.' }
& $testExe
if ($LASTEXITCODE -ne 0) { throw 'Transmitter tests failed.' }
Write-Output "Built $console"
