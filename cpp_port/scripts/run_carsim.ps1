<#
.SYNOPSIS
    一键启动 CarSim License Manager (cslm.exe -min) 并执行纯 C++ + CarSim 2020 闭环仿真实验。
.EXAMPLE
    .\run_carsim.ps1 -Suite smoke
    .\run_carsim.ps1 -Suite ch3 -Tier 1 -Resume
    .\run_carsim.ps1 -Suite ch4 -Scenario CI-7 -Method full -SaveTraj
#>
param(
    [ValidateSet("smoke", "ch3", "ch4", "ch5", "v2ch3", "v2ch4", "v2ch5", "v2base", "ch4kernel", "ch5kernel")]
    [string]$Suite = "smoke",
    [string]$Case = "",
    [string]$Scenario = "",
    [string]$Method = "",
    [int]$Tier = 0,
    [double]$V0 = 60.0,
    [double]$Mu = -1.0,
    [ValidateRange(0, [float]::MaxValue)]
    [float]$TimeTau,
    [double]$CtlSigmaMin,
    [double]$CtlABase,
    [double]$CbfAmpGain,
    [double]$CbfTtcRef,
    [double]$CbfDEnter,
    [double]$CbfLaneHalf,
    [double]$CiLocalRadius,
    [double]$CbfRThr,
    [double]$CbfGamma,
    [double]$CiD0,
    [double]$CiDv,
    [double]$CiTlc,
    [double]$CiDelay,
    [string]$ActorParams = "",
    [switch]$LegacyUctOutput,
    [string]$OutDir = (Join-Path $PSScriptRoot "..\..\results_cpp"),
    [string]$SimTemplate = (Join-Path $PSScriptRoot "..\..\MCTS_risk-based-CBF_exp"),
    [string]$ExePath = "",
    [switch]$SaveTraj,
    [switch]$Viewer,
    [switch]$Typical,
    [switch]$KeepErd,
    [switch]$Resume,
    [switch]$KeepCslm
)

$ErrorActionPreference = "Stop"
$RepoCpp = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($ExePath)) {
    if ($Suite -in @("ch4kernel", "ch5kernel", "v2ch5", "ch5")) {
        $ExePath = Join-Path $RepoCpp "..\out\build\ch4_rotated_release\rp_sim_runner.exe"
    } elseif ($Typical) {
        $ExePath = Join-Path $RepoCpp "..\out\build\typical20_release\rp_sim_runner.exe"
    } else {
        $ExePath = Join-Path $RepoCpp "..\out\build\vscode\rp_sim_runner.exe"
        if (-not (Test-Path -LiteralPath $ExePath)) {
            $ExePath = Join-Path $RepoCpp "build_cmake\rp_sim_runner.exe"
        }
    }
}
if ($Typical -and -not $PSBoundParameters.ContainsKey("OutDir")) {
    $OutDir = Join-Path $RepoCpp "..\results_cpp\vscode\carsim\typical20\terminal\$Suite"
}
if ($Suite -in @("ch4kernel", "ch5kernel") -and -not $PSBoundParameters.ContainsKey("OutDir")) {
    $OutDir = Join-Path $RepoCpp "..\results_cpp\$Suite\carsim"
}
if (-not (Test-Path $ExePath)) {
    throw "未找到可执行文件: $ExePath。请检查 -ExePath 或参考 docs/CPP_BACKEND_HANDOFF.md 第 2 节编译。"
}

# G:\risk 若带有 NTFS Low Mandatory Level 标签，直接原地启动的 exe 无法初始化依赖 USER32.dll 的 carsim_64.dll。
# 将静态自包含的单文件 rp_sim_runner.exe 复制到 %TEMP% 下 Medium 完整性目录即可无缝加载 CarSim DLL。
$SessionRoot = Join-Path $env:TEMP "rp_carsim_sessions"
New-Item -ItemType Directory -Force -Path $SessionRoot | Out-Null
$StageDir = Join-Path $SessionRoot ([guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $StageDir | Out-Null
$StagedExe = Join-Path $StageDir "rp_sim_runner.exe"
$Lease = Join-Path $StageDir "active.pid"
$Owner = Join-Path $SessionRoot "manager.json"
$ManagerLock = New-Object System.Threading.Mutex($false, "Local\RiskPlannerCarSimLease")

function Enter-ManagerLock {
    try { [void]$ManagerLock.WaitOne() }
    catch [System.Threading.AbandonedMutexException] { }
}

function Get-ActiveSessions {
    Get-ChildItem -LiteralPath $SessionRoot -Directory | Where-Object {
        $OtherLease = Join-Path $_.FullName "active.pid"
        if (Test-Path -LiteralPath $OtherLease) {
            $LeasePid = [int](Get-Content -LiteralPath $OtherLease -First 1)
            Get-Process -Id $LeasePid -ErrorAction SilentlyContinue
        }
    }
}

$RunnerArgs = @("--suite", $Suite, "--plant", "carsim", "--out", $OutDir, "--sim-template", $SimTemplate)
if ($PSBoundParameters.ContainsKey("V0")) {
    $RunnerArgs += @("--v0", $V0.ToString("R", [System.Globalization.CultureInfo]::InvariantCulture))
}
if ($ActorParams) {
    foreach ($Item in $ActorParams.Split(';')) {
        $RunnerArgs += @("--actor-param", $Item)
    }
}
if (-not [string]::IsNullOrWhiteSpace($Case)) { $RunnerArgs += @("--case", $Case) }
if (-not [string]::IsNullOrWhiteSpace($Scenario)) { $RunnerArgs += @("--scenario", $Scenario) }
if (-not [string]::IsNullOrWhiteSpace($Method)) { $RunnerArgs += @("--method", $Method) }
if ($Tier -gt 0) { $RunnerArgs += @("--tier", "$Tier") }
if ($Mu -gt 0) { $RunnerArgs += @("--mu", $Mu.ToString("R", [System.Globalization.CultureInfo]::InvariantCulture)) }
if ($PSBoundParameters.ContainsKey("TimeTau")) {
    $RunnerArgs += @("--time-tau", $TimeTau.ToString("R", [System.Globalization.CultureInfo]::InvariantCulture))
}
$Ch4Options = @{
    CtlSigmaMin = "--ctl-sigma-min"
    CtlABase = "--ctl-a-base"
    CbfAmpGain = "--cbf-amp-gain"
    CbfTtcRef = "--cbf-ttc-ref"
    CbfDEnter = "--cbf-d-enter"
    CbfLaneHalf = "--cbf-lane-half"
    CiLocalRadius = "--ci-local-radius"
    CbfRThr = "--cbf-r-thr"
    CbfGamma = "--cbf-gamma"
    CiD0 = "--ci-d0"
    CiDv = "--ci-dv"
    CiTlc = "--ci-tlc"
    CiDelay = "--ci-delay"
}
foreach ($Key in $Ch4Options.Keys) {
    if ($PSBoundParameters.ContainsKey($Key)) {
        $Number = $PSBoundParameters[$Key].ToString("R", [System.Globalization.CultureInfo]::InvariantCulture)
        $RunnerArgs += @($Ch4Options[$Key], $Number)
    }
}
if ($LegacyUctOutput) { $RunnerArgs += "--legacy-uct-output" }
if ($SaveTraj) { $RunnerArgs += "--save-traj" }
if ($Viewer) { $RunnerArgs += "--viewer" }
if ($Typical) { $RunnerArgs += "--typical" }
if ($KeepErd) { $RunnerArgs += "--keep-erd" }
if ($Resume) { $RunnerArgs += "--resume" }

$rc = 0
try {
    Copy-Item -LiteralPath $ExePath -Destination $StagedExe
    Enter-ManagerLock
    try {
        $Existing = Get-Process -Name "cslm" -ErrorAction SilentlyContinue
        if ($Existing -and (Test-Path -LiteralPath $Owner) -and @(Get-ActiveSessions).Count -eq 0) {
            # Crashed or closed sessions may have left a marker for a now-independent manager.
            Remove-Item -LiteralPath $Owner
        }
        Set-Content -LiteralPath $Lease -Value $PID
        if (-not $Existing) {
            $CslmPath = "G:\Carsim2020\Programs\cslm.exe"
            if (-not (Test-Path -LiteralPath $CslmPath)) { throw "未找到 CarSim License Manager: $CslmPath" }
            $Started = Start-Process -FilePath $CslmPath -ArgumentList "-min" -WindowStyle Hidden -PassThru
            @{ pid = $Started.Id; ticks = $Started.StartTime.ToUniversalTime().Ticks } |
                ConvertTo-Json | Set-Content -LiteralPath $Owner
            Start-Sleep -Seconds 2
        }
        if ($KeepCslm -and (Test-Path -LiteralPath $Owner)) {
            Remove-Item -LiteralPath $Owner
        }
    } finally { $ManagerLock.ReleaseMutex() }
    $AddedEnvironment = @()
    try {
        if (($Typical -and $Suite.StartsWith("v2")) -or $Suite -eq "ch5kernel") {
            $Defaults = @{RP_SAFETY_STAGE="3"; RP_MCTS_TRACE="1"}
            foreach ($Key in $Defaults.Keys) {
                if ($null -eq [Environment]::GetEnvironmentVariable($Key)) {
                    [Environment]::SetEnvironmentVariable($Key, $Defaults[$Key])
                    $AddedEnvironment += $Key
                }
            }
        }
        & $StagedExe @RunnerArgs
        $rc = $LASTEXITCODE
    } finally {
        foreach ($Key in $AddedEnvironment) {
            [Environment]::SetEnvironmentVariable($Key, $null)
        }
    }
} finally {
    Enter-ManagerLock
    try {
        if (Test-Path -LiteralPath $Lease) { Remove-Item -LiteralPath $Lease }
        $OtherSessions = @(Get-ActiveSessions)
        if ($OtherSessions.Count -eq 0 -and (Test-Path -LiteralPath $Owner)) {
            $Info = Get-Content -LiteralPath $Owner -Raw | ConvertFrom-Json
            $Manager = Get-Process -Id $Info.pid -ErrorAction SilentlyContinue
            $OtherRuns = Get-Process -Name "rp_sim_runner" -ErrorAction SilentlyContinue
            if (-not $OtherRuns -and $Manager -and $Manager.ProcessName -eq "cslm" -and
                $Manager.StartTime.ToUniversalTime().Ticks -eq $Info.ticks) {
                Stop-Process -InputObject $Manager -ErrorAction SilentlyContinue
            }
            Remove-Item -LiteralPath $Owner
        }
    } finally {
        $ManagerLock.ReleaseMutex()
        $ManagerLock.Dispose()
        if (Test-Path -LiteralPath $StagedExe) { Remove-Item -LiteralPath $StagedExe }
        Remove-Item -LiteralPath $StageDir
    }
}
exit $rc
