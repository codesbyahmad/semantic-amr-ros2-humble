<#
.SYNOPSIS
  Quick-mode shortcuts for semantic-amr-ros2-humble on Windows (PowerShell 5.1+ / 7+).

.DESCRIPTION
  Mode 1 — Dot-source into your PowerShell session (or $PROFILE):
    . .\scripts\windows_shortcuts.ps1
    open_cad
    open_proposal
    go_to "bottle"

  Mode 2 — Run a single command directly:
    .\scripts\windows_shortcuts.ps1 open_cad
    .\scripts\windows_shortcuts.ps1 sim_headless
    .\scripts\windows_shortcuts.ps1 go_to bottle

  Optional VM configuration (for SSH-backed ROS 2 shortcuts):
    $env:SEMANTIC_AMR_VM    = "user@<ubuntu-vm-ip>"   # or save in ~\.semantic_amr_vm
    $env:SEMANTIC_AMR_VM_WS = "~/semantic_amr_ws"     # default
#>

$script:AmrRepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path

function _AmrGetVmTarget {
    if ($env:SEMANTIC_AMR_VM) { return $env:SEMANTIC_AMR_VM.Trim() }
    $cfgFile = Join-Path $HOME ".semantic_amr_vm"
    if (Test-Path $cfgFile) {
        $line = (Get-Content $cfgFile -TotalCount 1).Trim()
        if ($line) { return $line }
    }
    throw "Ubuntu VM target not configured. Set `$env:SEMANTIC_AMR_VM = 'user@<vm-ip>' or write it to $cfgFile"
}

function _AmrGetVmWs {
    if ($env:SEMANTIC_AMR_VM_WS) { return $env:SEMANTIC_AMR_VM_WS.Trim() }
    return "~/semantic_amr_ws"
}

function _AmrFindFreeCad {
    $cmd = Get-Command freecad.exe, FreeCAD.exe -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($cmd) { return $cmd.Source }

    $searchRoots = @(
        "C:\Program Files\FreeCAD*",
        "C:\Program Files (x86)\FreeCAD*",
        (Join-Path $env:LOCALAPPDATA "Programs\FreeCAD*")
    )
    foreach ($root in $searchRoots) {
        $match = Get-ChildItem -Path $root -Filter "freecad.exe" -Recurse -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | Select-Object -First 1
        if ($match) { return $match.FullName }
    }
    return $null
}

function open_cad {
    param([string]$CadFile = "")
    if (-not $CadFile) {
        $defaultCad = Join-Path $script:AmrRepoRoot "cad\mini_bot_assembly.FCStd"
        if (Test-Path $defaultCad) {
            $CadFile = $defaultCad
        } else {
            $latest = Get-ChildItem (Join-Path $script:AmrRepoRoot "cad") -Filter "*.FCStd" -ErrorAction SilentlyContinue |
                Sort-Object LastWriteTime -Descending | Select-Object -First 1
            if ($latest) { $CadFile = $latest.FullName }
        }
    }
    if (-not $CadFile -or -not (Test-Path $CadFile)) {
        throw "No FreeCAD .FCStd file found under $($script:AmrRepoRoot)\cad"
    }
    $exe = _AmrFindFreeCad
    if (-not $exe) {
        throw "FreeCAD (freecad.exe) not found. Install FreeCAD or add its bin folder to PATH."
    }
    Start-Process -FilePath $exe -ArgumentList @("`"$CadFile`"") | Out-Null
    Write-Host "==> Opening FreeCAD: $CadFile"
}

function open_proposal {
    $pdf = Join-Path $script:AmrRepoRoot "docs\PROPOSAL.pdf"
    if (-not (Test-Path $pdf)) { throw "Proposal PDF not found: $pdf" }
    Start-Process $pdf | Out-Null
    Write-Host "==> Opening proposal PDF: $pdf"
}

function open_repo {
    Start-Process explorer.exe -ArgumentList @($script:AmrRepoRoot) | Out-Null
}

function sync_repo {
    param([switch]$IncludeVm)
    Push-Location $script:AmrRepoRoot
    try {
        git pull origin main
    } finally {
        Pop-Location
    }
    if ($IncludeVm) {
        vm_cmd "git pull origin main"
    }
}

function vm_ssh {
    $vm = _AmrGetVmTarget
    $ws = _AmrGetVmWs
    ssh -t $vm "cd $ws && bash -l"
}

function vm_cmd {
    param([Parameter(Mandatory = $true, Position = 0)][string]$Command)
    $vm = _AmrGetVmTarget
    $ws = _AmrGetVmWs
    $body = "set -euo pipefail`ncd $ws`n$Command"
    $b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($body -replace "`r`n", "`n")))
    ssh -o BatchMode=yes $vm "echo $b64 | base64 -d | bash -s"
}

function _AmrVmShortcut {
    param(
        [Parameter(Mandatory = $true)][string]$Shortcut,
        [string[]]$ExtraArgs = @(),
        [switch]$Interactive
    )
    $vm = _AmrGetVmTarget
    $ws = _AmrGetVmWs
    $quoted = ($ExtraArgs | ForEach-Object { "'" + ($_ -replace "'", "'`"'`"'") + "'" }) -join " "
    $script = "cd $ws && ./scripts/env_shortcuts.sh $Shortcut"
    if ($quoted) { $script = "$script $quoted" }
    if ($Interactive) {
        ssh -t $vm $script
    } else {
        $b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($script -replace "`r`n", "`n")))
        ssh $vm "echo $b64 | base64 -d | bash -s"
    }
}

function sim_up       { _AmrVmShortcut -Shortcut "sim_up"       -ExtraArgs $args -Interactive }
function gz_sim       { _AmrVmShortcut -Shortcut "gz_sim"       -ExtraArgs $args -Interactive }
function sim_headless { _AmrVmShortcut -Shortcut "sim_headless" -ExtraArgs $args }
function rviz_up      { _AmrVmShortcut -Shortcut "rviz_up"      -ExtraArgs $args -Interactive }
function go_to        { _AmrVmShortcut -Shortcut "go_to"        -ExtraArgs $args }
function sim_kill     { _AmrVmShortcut -Shortcut "sim_kill"     -ExtraArgs $args }
function ws_build     { _AmrVmShortcut -Shortcut "ws_build"     -ExtraArgs $args }

function amr_help {
    @"
semantic-amr-ros2-humble Windows quick-mode shortcuts (Repo: $($script:AmrRepoRoot))

  open_cad [file]      Open cad\mini_bot_assembly.FCStd (or latest .FCStd) in FreeCAD
  open_proposal        Open docs\PROPOSAL.pdf
  open_repo            Open repo folder in Windows Explorer
  sync_repo [-IncludeVm]  git pull origin main on Windows (and optionally on Ubuntu VM)
  vm_ssh               SSH into Ubuntu VM at SEMANTIC_AMR_VM_WS (default ~/semantic_amr_ws)
  vm_cmd "<bash>"      Run a bash command inside the VM workspace
  sim_up [args]        Run full sim on VM (requires DISPLAY on VM desktop)
  gz_sim [args]        Run Gazebo-only sim on VM
  sim_headless [args]  Run headless full stack on VM
  rviz_up [real]       Run RViz2 (view_bot.rviz) on VM
  go_to "label" [c]    Send ResolveSemanticGoal via VM
  sim_kill             Stop stray ROS 2 / Gazebo / RViz2 processes on VM
  ws_build [pkg...]    Isolated colcon Release build on VM

Configure VM host:  `$env:SEMANTIC_AMR_VM = "user@<vm-ip>"  (or write to ~\.semantic_amr_vm)
"@ | Write-Host
}

# Support direct script invocation: .\scripts\windows_shortcuts.ps1 <command> [args...]
if ($MyInvocation.InvocationName -ne "." -and $args.Count -gt 0) {
    $cmdName = $args[0]
    $rest = if ($args.Count -gt 1) { $args[1..($args.Count - 1)] } else { @() }
    $allowed = @(
        "open_cad", "open_proposal", "open_repo", "sync_repo", "vm_ssh", "vm_cmd",
        "sim_up", "gz_sim", "sim_headless", "rviz_up", "go_to", "sim_kill", "ws_build", "amr_help"
    )
    if ($allowed -contains $cmdName) {
        & $cmdName @rest
    } else {
        Write-Error "Unknown shortcut: $cmdName"
        amr_help
        exit 2
    }
}
