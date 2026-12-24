$ErrorActionPreference = "Stop"

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$csc = "C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
$envDte = "C:\Program Files (x86)\Beckhoff\TcXaeShell\Common7\IDE\PublicAssemblies\envdte.dll"
$envDte80 = "C:\Program Files (x86)\Beckhoff\TcXaeShell\Common7\IDE\PublicAssemblies\envdte80.dll"
$tcSysMgr = "C:\TwinCAT\3.1\Components\TcBlockDiagram\Common\TCatSysManagerLib.dll"

foreach ($f in @($csc, $envDte, $envDte80, $tcSysMgr)) {
    if (-not (Test-Path $f)) {
        throw "Required file not found: $f"
    }
}

$outExe = Join-Path $scriptDir "TcAutoBuild.exe"
$srcFile = Join-Path $scriptDir "Program.cs"

& $csc /nologo /target:exe /platform:x64 "/out:$outExe" `
    "/link:$envDte" `
    "/link:$envDte80" `
    "/link:$tcSysMgr" `
    "$srcFile"

if ($LASTEXITCODE -ne 0) {
    throw "csc.exe failed with exit code $LASTEXITCODE"
}

Write-Host "[OK] Built $outExe"
