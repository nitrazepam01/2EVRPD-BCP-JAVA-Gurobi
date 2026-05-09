param(
    [string[]]$Instances = @(),
    [string]$Pattern = "2E-VRP-D_instances\25_customers\Cardiff25_*.txt",
    [int]$MaxTime = 180,
    [int]$NodeTime = 130,
    [int]$PricingTime = 20,
    [int]$Columns = 160,
    [int]$PricePool = 3,
    [int]$Labels = 500000,
    [int]$Bucket = 140,
    [int]$SchedulesPerExtension = 300,
    [int]$MaxNeighborhood = 14,
    [int]$HeurCols = 5000,
    [int]$WallTimeGrace = 10,
    [switch]$Exact,
    [switch]$FullTree,
    [switch]$R1C,
    [int]$SubsetRowCuts = 30,
    [int]$SubsetRowPerCustomer = 0,
    [int]$SubsetRowTotal = 0,
    [double]$SubsetRowMinViolation = 0.00001,
    [switch]$PricingStats,
    [string]$OutDir = "benchmark_logs"
)

$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot

if (-not (Test-Path ".\out")) {
    & ".\build.bat"
}

New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$GurobiHome = $env:GUROBI_HOME
if ([string]::IsNullOrWhiteSpace($GurobiHome)) {
    throw "GUROBI_HOME is not set. Set it to your Gurobi win64 directory before running this script."
}
$GurobiJar = Join-Path $GurobiHome "lib\gurobi.jar"
$GurobiBin = Join-Path $GurobiHome "bin"
if (-not (Test-Path $GurobiJar)) {
    throw "Gurobi Java jar not found: $GurobiJar"
}
$JavaClassPath = ".\out;$GurobiJar"

if ($Instances.Count -gt 0) {
    $Instances = $Instances |
        ForEach-Object { $_ -split "," } |
        ForEach-Object { $_.Trim().Trim("'").Trim('"') } |
        Where-Object { $_ -ne "" }
}

if ($Instances.Count -eq 0) {
    $Instances = Get-ChildItem -Path $Pattern | Sort-Object Name | ForEach-Object { $_.FullName }
} else {
    $Instances = $Instances | ForEach-Object { (Resolve-Path $_).Path }
}

$rows = @()
foreach ($instance in $Instances) {
    $name = Split-Path $instance -Leaf
    $base = [IO.Path]::GetFileNameWithoutExtension($name)
    $stamp = Get-Date -Format "yyyyMMdd_HHmmss"
    $log = Join-Path $OutDir "$base`_$stamp.log"

    Write-Host "==> $name"
    $args = @($instance)
    if (-not $FullTree) {
        $args += "--root-only"
    }
    $args += @(
        "--time", $MaxTime,
        "--node-time", $NodeTime,
        "--pricing-time", $PricingTime,
        "--cols", $Columns,
        "--price-pool", $PricePool,
        "--labels", $Labels,
        "--bucket", $Bucket,
        "--scheds", $SchedulesPerExtension,
        "--max-neighborhood", $MaxNeighborhood,
        "--heur-cols", $HeurCols,
        "--quiet"
    )
    if ($Exact) {
        $args += "--exact"
    }
    if ($R1C) {
        $args += @(
            "--r1c",
            "--sr-cuts", $SubsetRowCuts,
            "--sr-per-customer", $SubsetRowPerCustomer,
            "--sr-total", $SubsetRowTotal,
            "--sr-min-viol", $SubsetRowMinViolation
        )
    }
    if ($PricingStats) {
        $args += "--pricing-stats"
    }
    $javaArgs = @(
        "-Djava.library.path=$GurobiBin",
        "-cp", $JavaClassPath,
        "evrpd.Main"
    ) + $args

    $stdout = Join-Path $OutDir "$base`_$stamp.stdout.tmp"
    $stderr = Join-Path $OutDir "$base`_$stamp.stderr.tmp"
    $process = Start-Process -FilePath "java" -ArgumentList $javaArgs `
        -RedirectStandardOutput $stdout -RedirectStandardError $stderr `
        -PassThru -WindowStyle Hidden
    $timedOut = -not $process.WaitForExit(($MaxTime + $WallTimeGrace) * 1000)
    if ($timedOut) {
        & taskkill.exe /PID $process.Id /T /F | Out-Null
        Start-Sleep -Milliseconds 500
        if (Get-Process -Id $process.Id -ErrorAction SilentlyContinue) {
            Stop-Process -Id $process.Id -Force -ErrorAction SilentlyContinue
        }
        $process.WaitForExit(5000) | Out-Null
    }

    $output = @()
    if (Test-Path $stdout) { $output += Get-Content $stdout }
    if (Test-Path $stderr) { $output += Get-Content $stderr }
    if (Test-Path $stdout) { Remove-Item -Force -ErrorAction SilentlyContinue $stdout }
    if (Test-Path $stderr) { Remove-Item -Force -ErrorAction SilentlyContinue $stderr }
    if ($timedOut) {
        $output += "[BENCHMARK] Wall time limit reached: MaxTime=$MaxTime, WallTimeGrace=$WallTimeGrace"
    }
    $output | Tee-Object -FilePath $log

    $text = $output -join "`n"
    $row = [ordered]@{
        Instance = $name
        Primal = ""
        Dual = ""
        Gap = ""
        NotProvenReason = ""
        Nodes = ""
        Elapsed = ""
        FinishedTree = ""
        TimedOut = $timedOut
        InitialUB = ""
        LastIncumbent = ""
        Schedules = ""
        SprPruned = ""
        Log = $log
    }

    if ($text -match "Initial integer RMP UB:\s+([0-9.]+)") {
        $row.InitialUB = $Matches[1].Trim()
    }
    $incumbentMatches = [regex]::Matches($text, "New incumbent\s+([0-9.]+)")
    if ($incumbentMatches.Count -gt 0) {
        $row.LastIncumbent = $incumbentMatches[$incumbentMatches.Count - 1].Groups[1].Value
    }
    if ($text -match "Primal bound:\s+([^\r\n]+)") { $row.Primal = $Matches[1].Trim() }
    if ($row.Primal -eq "" -and $row.LastIncumbent -ne "") { $row.Primal = $row.LastIncumbent }
    if ($row.Primal -eq "" -and $row.InitialUB -ne "") { $row.Primal = $row.InitialUB }
    if ($text -match "Dual bound:\s+([^\r\n]+)") { $row.Dual = $Matches[1].Trim() }
    if ($text -match "Not proven reason:\s+([^\r\n]+)") { $row.NotProvenReason = $Matches[1].Trim() }
    if ($text -match "Gap:\s+([^\r\n]+)") { $row.Gap = $Matches[1].Trim() }
    if ($text -match "Nodes:\s+([^\r\n]+)") { $row.Nodes = $Matches[1].Trim() }
    if ($text -match "Elapsed:\s+([^\r\n]+)") { $row.Elapsed = $Matches[1].Trim() }
    if ($text -match "Finished tree:\s+([^\r\n]+)") { $row.FinishedTree = $Matches[1].Trim() }
    if ($text -match "Drone schedule DP:\s+schedules=(\d+)(?:,\s+sprPruned=(\d+))?") {
        $row.Schedules = $Matches[1]
        if ($Matches.Count -gt 2) {
            $row.SprPruned = $Matches[2]
        }
    }

    $rows += [pscustomobject]$row
}

$summary = Join-Path $OutDir ("summary_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv")
$rows | Export-Csv -NoTypeInformation -Encoding UTF8 -Path $summary
$rows | Format-Table -AutoSize
Write-Host "Summary CSV: $summary"
