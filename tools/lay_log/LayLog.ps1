# Lay log luot chay tu xe do line ve thu muc "logs" (cung cho voi file nay).
# Dung: nhap dup LayLog.bat. Nho DONG Serial Monitor cua Arduino IDE truoc.
param([string]$Port = "", [int]$WaitBoot = 4)
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$logs = Join-Path $here "logs"
New-Item -ItemType Directory -Force -Path $logs | Out-Null

function Find-Port {
    $all = @()
    try {
        $all = @(Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match "\((COM\d+)\)" })
    } catch { }
    $esp = @($all | Where-Object { $_.Name -match "CP210|CH340|CH910|USB-SERIAL|USB Serial|Silicon Labs" })
    if ($esp.Count -eq 0) { $esp = $all }
    if ($esp.Count -eq 0) { throw "Khong thay cong COM nao. Kiem tra cap USB va driver CP2102/CH340." }
    if ($esp.Count -eq 1) { return ([regex]::Match($esp[0].Name, "COM\d+")).Value }
    Write-Host "Co nhieu cong:"
    foreach ($e in $esp) { Write-Host "  $($e.Name)" }
    return (Read-Host "Go ten cong cua xe (vi du COM15)").Trim()
}

function Read-Until($sp, [string[]]$marks, [int]$idleSec) {
    $lines = New-Object System.Collections.Generic.List[string]
    $buf = ""
    $last = Get-Date
    while (((Get-Date) - $last).TotalSeconds -lt $idleSec) {
        $t = $sp.ReadExisting()
        if ($t.Length -eq 0) { Start-Sleep -Milliseconds 20; continue }
        $last = Get-Date
        $buf += $t
        $parts = $buf -split "`n"
        $buf = $parts[$parts.Length - 1]
        for ($i = 0; $i -lt $parts.Length - 1; $i++) {
            $l = $parts[$i].TrimEnd("`r")
            $lines.Add($l)
            foreach ($m in $marks) { if ($l.StartsWith($m)) { return , $lines } }
        }
    }
    return , $lines
}

if ($Port -eq "") { $Port = Find-Port }
Write-Host "Mo $Port ..."
$sp = New-Object System.IO.Ports.SerialPort($Port, 115200)
$sp.ReadBufferSize = 1048576
$sp.Encoding = [System.Text.Encoding]::ASCII
$sp.DtrEnable = $false
$sp.RtsEnable = $false
try { $sp.Open() } catch {
    [System.IO.File]::WriteAllText((Join-Path $logs "ketqua.txt"), "KHONG mo duoc ${Port}: $($_.Exception.Message)`r`nCac cong dang co: $([System.IO.Ports.SerialPort]::GetPortNames() -join ', ')`r`n")
    Write-Host "KHONG mo duoc $Port. Dong Serial Monitor / Arduino IDE roi thu lai." -ForegroundColor Red
    throw
}
$new = 0
$report = New-Object System.Collections.Generic.List[string]
function Say([string]$m) { Write-Host $m; $report.Add($m) }
try {
    Write-Host "Cho xe khoi dong $WaitBoot giay ..."
    Start-Sleep -Seconds $WaitBoot
    [void]$sp.ReadExisting()
    $runs = @()
    for ($try = 1; $try -le 3 -and $runs.Count -eq 0; $try++) {
        $sp.Write("`nruns`n")
        $runs = @((Read-Until $sp @("=== RUNS_END") 4) | Where-Object { $_.StartsWith("RUN,") })
    }
    if ($runs.Count -eq 0) {
        # Firmware cu (khong co lenh "runs"), hoac cong COM can khoi dong lai xe
        for ($try = 1; $try -le 2; $try++) {
            [void]$sp.ReadExisting()
            $sp.Write("`nstatus`n")
            Start-Sleep -Milliseconds 800
            $stt = $sp.ReadExisting()
            Say "Tra loi status: $($stt.Trim())"
            $sp.Write("dump`n")
            $lines = Read-Until $sp @("=== DUMP_END", "=== DUMP_NONE") 5
            $rows = @($lines | Where-Object { $_ -match "^\d+,-?\d+," }).Count
            Say "Dump kieu cu: $rows dong"
            if ($rows -gt 0) {
                $path = Join-Path $logs ("cu_{0}_{1}dong.csv" -f (Get-Date -Format "yyyyMMdd_HHmmss"), $rows)
                [System.IO.File]::WriteAllLines($path, $lines)
                $new++
                break
            }
            Say "Khoi dong lai xe bang chan RTS roi thu lai"
            $sp.RtsEnable = $true; Start-Sleep -Milliseconds 100; $sp.RtsEnable = $false
            Start-Sleep -Seconds $WaitBoot
            $boot = $sp.ReadExisting()
            Say "Luc khoi dong xe in ra: $($boot.Trim())"
        }
    }
    foreach ($r in $runs) { Say $r }
    foreach ($r in $runs) {
        # RUN,so,uid,mode,ket_qua,giay,mm,so_mau
        $f = $r.Split(",")
        $name = "run_{0:000}_{1}_{2}_{3}s_{4}.csv" -f [int]$f[1], $f[3], $f[4], $f[5], $f[2]
        $path = Join-Path $logs $name
        if (Test-Path $path) { Say "Da co $name"; continue }
        $done = $false
        for ($try = 1; $try -le 2 -and -not $done; $try++) {
            Say "Dang lay $name ..."
            [void]$sp.ReadExisting()
            $sp.Write("dump $($f[1])`n")
            $lines = Read-Until $sp @("=== DUMP_END", "=== DUMP_NONE") 5
            $start = $lines.IndexOf("=== DUMP_START ===")
            $rows = @($lines | Where-Object { $_ -match "^\d+,\d+," }).Count
            if ($start -ge 0 -and $rows -eq [int]$f[7]) {
                $keep = $lines.GetRange($start + 1, $lines.Count - $start - 2)
                [System.IO.File]::WriteAllLines($path, $keep)
                $done = $true
                $new++
            } else {
                Say "  thieu dong ($rows / $($f[7])), thu lai"
            }
        }
        if (-not $done) { Say "  KHONG lay duoc luot nay" }
    }
} catch {
    Say "LOI: $($_.Exception.Message)"
} finally {
    $sp.Close()
    $report.Add("Xong $(Get-Date -Format 'HH:mm:ss'), $new luot moi, cong $Port")
    [System.IO.File]::WriteAllLines((Join-Path $logs "ketqua.txt"), $report)
}
Write-Host ""
Write-Host "Xong: $new luot moi, luu tai $logs" -ForegroundColor Green
