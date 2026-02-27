param(
    [string]$Port,
    [int]$Cycles = 10,
    [int]$MonitorSeconds = 45,
    [string]$IdfPath = "C:\Espressif\frameworks\esp-idf-v5.5.2",
    [int]$Baud = 460800,
    [switch]$SkipBuild
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($Port)) {
    Write-Host "Missing -Port. Example: .\scripts\ble_loop_test.ps1 -Port COM6 -Cycles 20 -MonitorSeconds 60"
    exit 2
}

$ProjectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$ExportBat = Join-Path $IdfPath "export.bat"
$IdfPy = Join-Path $IdfPath "tools\idf.py"

if (!(Test-Path $ExportBat)) {
    Write-Host "ESP-IDF export script not found: $ExportBat"
    exit 2
}
if (!(Test-Path $IdfPy)) {
    Write-Host "ESP-IDF idf.py not found: $IdfPy"
    exit 2
}

$Timestamp = Get-Date -Format "yyyyMMdd_HHmmss"
$LogDir = Join-Path $ProjectRoot ("monitor_logs\" + $Timestamp)
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

function Start-IdfProcess {
    param(
        [string]$IdfArgs,
        [string]$LogFile
    )

    $errFile = "$LogFile.err"
    $cmd = "chcp 65001>nul && set PYTHONIOENCODING=utf-8 && $ExportBat && python $IdfPy $IdfArgs"
    $p = Start-Process `
        -FilePath "cmd.exe" `
        -ArgumentList "/c $cmd" `
        -WorkingDirectory $ProjectRoot `
        -PassThru `
        -NoNewWindow `
        -RedirectStandardOutput $LogFile `
        -RedirectStandardError $errFile
    return $p
}

function Wait-IdfProcess {
    param(
        [System.Diagnostics.Process]$Proc,
        [int]$TimeoutSeconds = 0
    )

    if ($TimeoutSeconds -le 0) {
        $Proc.WaitForExit()
        $Proc.Refresh()
        return [int]$Proc.ExitCode
    }

    $ok = $Proc.WaitForExit($TimeoutSeconds * 1000)
    if ($ok) {
        $Proc.Refresh()
        return [int]$Proc.ExitCode
    }

    cmd /c "taskkill /PID $($Proc.Id) /T /F" | Out-Null
    Start-Sleep -Milliseconds 300
    return 124
}

function Analyze-MonitorLog {
    param([string]$LogPath)

    $raw = ""
    $errPath = "$LogPath.err"
    if (Test-Path $LogPath) {
        $raw = [string](Get-Content -Path $LogPath -Raw -ErrorAction SilentlyContinue)
        if ($null -eq $raw) { $raw = "" }
    }
    if (Test-Path $errPath) {
        $errRaw = [string](Get-Content -Path $errPath -Raw -ErrorAction SilentlyContinue)
        if ($null -ne $errRaw) { $raw += "`n" + $errRaw }
    }

    $leftConn = $raw -match "\[LEFT\] CONNECTED"
    $rightConn = $raw -match "\[RIGHT\] CONNECTED"
    $leftText = $raw -match "\[LEFT\] Text sent:"
    $rightText = $raw -match "\[RIGHT\] Text sent:"

    $scanErrors = [regex]::Matches($raw, "scan (not active|already active)") | Select-Object -First 5
    $discReasons = [regex]::Matches($raw, "DISCONNECTED reason=0x[0-9A-Fa-f]+") | Select-Object -First 8

    [PSCustomObject]@{
        LeftConnected = $leftConn
        RightConnected = $rightConn
        LeftTextSent = $leftText
        RightTextSent = $rightText
        Success = ($leftConn -and $rightConn -and $leftText -and $rightText)
        ScanErrors = ($scanErrors | ForEach-Object { $_.Value } | Sort-Object -Unique)
        DisconnectReasons = ($discReasons | ForEach-Object { $_.Value } | Sort-Object -Unique)
    }
}

function Stop-SerialHolders {
    param([string]$PortName)
    $selfPid = $PID
    $targets = Get-CimInstance Win32_Process | Where-Object {
        $_.ProcessId -ne $selfPid -and
        ($_.Name -match 'python|cmd|putty|tterm|arduino') -and
        ($_.CommandLine -match [regex]::Escape($PortName) -or
         $_.CommandLine -match 'esp_idf_monitor' -or
         $_.CommandLine -match 'idf\.py.+monitor' -or
         $_.CommandLine -match 'esptool')
    }

    foreach ($t in $targets) {
        try {
            Stop-Process -Id $t.ProcessId -Force -ErrorAction Stop
            Write-Host ("Killed serial holder PID {0} ({1})" -f $t.ProcessId, $t.Name)
        } catch {
            Write-Host ("Could not kill PID {0}: {1}" -f $t.ProcessId, $_.Exception.Message)
        }
    }
}

function Read-CombinedLog {
    param([string]$LogPath)
    $raw = ""
    if (Test-Path $LogPath) {
        $tmp = [string](Get-Content -Path $LogPath -Raw -ErrorAction SilentlyContinue)
        if ($null -ne $tmp) { $raw += $tmp }
    }
    $errPath = "$LogPath.err"
    if (Test-Path $errPath) {
        $tmpErr = [string](Get-Content -Path $errPath -Raw -ErrorAction SilentlyContinue)
        if ($null -ne $tmpErr) {
            if ($raw.Length -gt 0) { $raw += "`n" }
            $raw += $tmpErr
        }
    }
    return $raw
}

function Has-IdfFailure {
    param([string]$LogPath)
    $raw = Read-CombinedLog -LogPath $LogPath
    if ([string]::IsNullOrWhiteSpace($raw)) { return $true }

    $patterns = @(
        "FAILED:",
        "ninja: build stopped",
        "ninja failed with exit code",
        "can't open file",
        "error: ld returned",
        "A fatal error occurred",
        "No such file or directory",
        "The system cannot find the path specified"
    )
    foreach ($p in $patterns) {
        if ($raw -match [regex]::Escape($p)) { return $true }
    }
    return $false
}

$successCycle = $null

Write-Host "Project: $ProjectRoot"
Write-Host "Logs: $LogDir"
Write-Host "Port: $Port  Cycles: $Cycles  MonitorSeconds: $MonitorSeconds"

for ($i = 1; $i -le $Cycles; $i++) {
    Write-Host ""
    Write-Host "=== Cycle $i/$Cycles ==="

    Stop-SerialHolders -PortName $Port
    Start-Sleep -Milliseconds 400

    if (-not $SkipBuild) {
        $buildLog = Join-Path $LogDir ("cycle_{0:D2}_build.log" -f $i)
        $buildProc = Start-IdfProcess -IdfArgs "build" -LogFile $buildLog
        $buildExit = Wait-IdfProcess -Proc $buildProc
        if ($buildExit -ne 0 -or (Has-IdfFailure -LogPath $buildLog)) {
            Write-Host "Build failed on cycle $i (exit $buildExit). See: $buildLog"
            continue
        }
        Write-Host "Build OK"
    }

    $flashLog = Join-Path $LogDir ("cycle_{0:D2}_flash.log" -f $i)
    $flashProc = Start-IdfProcess -IdfArgs "-p $Port -b $Baud flash" -LogFile $flashLog
    $flashExit = Wait-IdfProcess -Proc $flashProc
    if ($flashExit -ne 0 -or (Has-IdfFailure -LogPath $flashLog)) {
        Write-Host "Flash failed on cycle $i (exit $flashExit). See: $flashLog"
        continue
    }
    Write-Host "Flash OK"

    $monitorLog = Join-Path $LogDir ("cycle_{0:D2}_monitor.log" -f $i)
    $monitorProc = Start-IdfProcess -IdfArgs "-p $Port monitor" -LogFile $monitorLog
    $monitorExit = Wait-IdfProcess -Proc $monitorProc -TimeoutSeconds $MonitorSeconds
    if ($monitorExit -eq 124) {
        Write-Host "Monitor timed window reached ($MonitorSeconds s), parsing log..."
    } elseif ($monitorExit -ne 0) {
        Write-Host "Monitor exited with code $monitorExit, parsing log anyway..."
    }

    $result = Analyze-MonitorLog -LogPath $monitorLog
    Write-Host ("LEFT_CONN={0} RIGHT_CONN={1} LEFT_TEXT={2} RIGHT_TEXT={3}" -f `
        $result.LeftConnected, $result.RightConnected, $result.LeftTextSent, $result.RightTextSent)

    if ($result.ScanErrors.Count -gt 0) {
        Write-Host "Scan errors seen:"
        $result.ScanErrors | ForEach-Object { Write-Host "  $_" }
    }
    if ($result.DisconnectReasons.Count -gt 0) {
        Write-Host "Disconnect reasons seen:"
        $result.DisconnectReasons | ForEach-Object { Write-Host "  $_" }
    }

    if ($result.Success) {
        $successCycle = $i
        Write-Host "SUCCESS: both sides connected and both sides sent text."
        break
    } else {
        Write-Host "Not successful in cycle $i."
    }
}

Write-Host ""
if ($null -ne $successCycle) {
    Write-Host "PASS in cycle $successCycle. Logs: $LogDir"
    exit 0
} else {
    Write-Host "FAIL: no full success within $Cycles cycles. Logs: $LogDir"
    exit 1
}
