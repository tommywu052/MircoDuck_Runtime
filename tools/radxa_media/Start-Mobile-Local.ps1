param([string]$Duck = '192.0.2.10', [int]$Port = 8097)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$logDir = Join-Path $projectRoot "output/mobile-local/$Port"
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$listener = Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue
if ($listener) {
    Write-Host "Port $Port is already running. Open http://localhost:$Port/"
    return
}
$pythonExe = (Get-Command python -ErrorAction Stop).Source
$scriptPath = Join-Path $PSScriptRoot 'mobile_local.py'
$arguments = @('-u', ('"' + $scriptPath + '"'), '--duck', $Duck, '--port', "$Port")
$process = Start-Process -FilePath $pythonExe -ArgumentList $arguments -WorkingDirectory $projectRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $logDir 'server.out.log') -RedirectStandardError (Join-Path $logDir 'server.err.log') -PassThru
$process.Id | Set-Content (Join-Path $logDir 'server.pid')
for ($attempt = 0; $attempt -lt 30; $attempt++) {
    $process.Refresh()
    if ($process.HasExited) { throw "Local controller stopped. Check $logDir/server.err.log" }
    try {
        $response = Invoke-WebRequest "http://127.0.0.1:$Port/" -UseBasicParsing -TimeoutSec 2
        if ($response.StatusCode -eq 200) {
            Write-Host "Controller: http://localhost:$Port/  Duck: $Duck  PID: $($process.Id)"
            return
        }
    } catch {}
    Start-Sleep -Milliseconds 200
}
throw "Local controller did not become ready. Check $logDir/server.err.log"
