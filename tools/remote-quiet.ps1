# Test-box mode for a Windows test machine (tools/remote.py quiet HOST): Windows PowerShell 5.1, run elevated over
# ssh as the logged-on desktop user. Nothing it does outlives a restart:
#   class A, runtime only: services stopped (their start type untouched), tray apps ended (they come back at the next
#     logon, or with -Mode undo), the display put to sleep from a task in the desktop session (any input wakes it);
#   class B, persisted settings: each original value is saved to C:\lpf\quiet\revert.json BEFORE it is changed, and a
#     one-shot SYSTEM task triggered at startup (lpf-quiet-restore) puts every saved value back, then deletes itself,
#     the manifest and the runtime state. -Mode undo runs the same restore now.
# Modes: apply (idempotent), status, undo, restore (the startup task's action). -Items services,apps,display,wu: only
# those (apply and undo; services, apps and display undo together). -Json: status as JSON.
# -Test: the class B machinery on stand-in values under HKLM:\SOFTWARE\lpf-quiet-test, with its own directory and
# startup task, so the save, the startup task and the restore can be tried without touching the real settings.
param([string]$Mode = 'status', [string]$Items = '', [switch]$Json, [switch]$Test)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$Dir = if ($Test) { 'C:\lpf\quiet\test' } else { 'C:\lpf\quiet' }
$Manifest = Join-Path $Dir 'revert.json'
$Runtime = Join-Path $Dir 'runtime.json'
$Self = 'C:\lpf\quiet\quiet.ps1'
$RestoreTask = if ($Test) { 'lpf-quiet-restore-test' } else { 'lpf-quiet-restore' }
$SessionTask = 'lpf-quiet-session'

# --- what quiet mode does -------------------------------------------------------------------------------------------

# Services stopped for the duration (class A). Start types are never changed: Automatic ones start again at boot.
# Not stopped: WSearch (6.5 CPU s in 10 h of uptime, and something starts it again within minutes), wuauserv, UsoSvc,
# BITS and WaaSMedicSvc (the update stack is left alone), WinDefend (real-time protection stays on).
$QuietServices = @('SysMain', 'DoSvc', 'DiagTrack')
# Tray apps of the desktop session ended (class A, only with -Items apps): background helpers only, never a program that can hold the
# user's unsaved work. They come back at the next logon; -Mode undo starts them again with their own command lines.
# Not ended: explorer and the shell's own hosts (SearchApp, StartMenuExperienceHost, ...), anything the user works in
# (browsers, editors, Settings), tailscale-ipn, NVDisplay.Container, SecurityHealthSystray and MusNotifyIcon (Windows
# Update's own icon: the update stack is left alone).
$QuietApps = @('OneDrive', 'OneDrive.Sync.Service', 'PhoneExperienceHost', 'LCore', 'RAVCpl64', 'igfxEM')
# Started again by undo with their own command lines; the others come back by themselves (OneDrive starts its sync
# service) or at the next logon (a packaged app cannot be started from its exe path)
$RestartApps = @('OneDrive', 'LCore', 'RAVCpl64', 'igfxEM')

# Persisted settings (class B): Windows Update may restart the machine by itself outside active hours when an update
# is pending, which logs the desktop user off for good on a machine nobody can log on to remotely. Active hours are
# moved to start at the hour quiet mode is applied (18 hours, the most Windows allows), and the policy that keeps
# Windows Update from restarting while a user is logged on is set. Both are put back at the next startup.
function Get-BItems {
  $now = (Get-Date).Hour
  if ($Test) {
    return @(
      @{ path = 'HKLM:\SOFTWARE\lpf-quiet-test'; name = 'ActiveHoursStart'; value = $now; kind = 'DWord' },
      @{ path = 'HKLM:\SOFTWARE\lpf-quiet-test\Policies\AU'; name = 'NoAutoRebootWithLoggedOnUsers'; value = 1; kind = 'DWord' }
    )
  }
  return @(
    @{ path = 'HKLM:\SOFTWARE\Microsoft\WindowsUpdate\UX\Settings'; name = 'ActiveHoursStart'; value = $now; kind = 'DWord' },
    @{ path = 'HKLM:\SOFTWARE\Microsoft\WindowsUpdate\UX\Settings'; name = 'ActiveHoursEnd'; value = (($now + 18) % 24); kind = 'DWord' },
    @{ path = 'HKLM:\SOFTWARE\Policies\Microsoft\Windows\WindowsUpdate\AU'; name = 'NoAutoRebootWithLoggedOnUsers'; value = 1; kind = 'DWord' }
  )
}

# Without -Items: services, display, wu. Tray apps only when asked for (-Items apps): measured, they cost too little
# to matter (about 9 CPU s in 10 h together) and ending them changes the desktop for whoever sits at it.
$DefaultItems = @('services', 'display', 'wu')
function Want([string]$item) {
  if (-not $Items) { return $DefaultItems -contains $item }
  return (($Items -split ',') -contains $item)
}

function Boot-Time { return (Get-CimInstance Win32_OperatingSystem).LastBootUpTime.ToUniversalTime().ToString('s') }

function Read-JsonFile([string]$p) {
  if (Test-Path $p) { return (Get-Content -Raw $p | ConvertFrom-Json) }
  return $null
}

function Write-JsonFile([string]$p, $obj) {
  $tmp = "$p.tmp"
  $obj | ConvertTo-Json -Depth 6 | Set-Content -Encoding UTF8 $tmp
  Move-Item -Force $tmp $p
}

# (schtasks /Query writes to stderr when there is none, which this script's error preference would make fatal)
function Task-Exists([string]$name) { return [bool](Get-ScheduledTask -TaskName $name -TaskPath '\' -ErrorAction SilentlyContinue) }

function Desktop-User { return (Get-CimInstance Win32_ComputerSystem).UserName }

# A command run in the desktop user's session (the display, starting tray apps again): a one-shot /IT task.
function Run-InSession([string]$cmdFile, [int]$wait = 30) {
  $user = Desktop-User
  if (-not $user) { throw 'nobody is logged on to the desktop' }
  $done = "$cmdFile.done"
  Remove-Item -ErrorAction SilentlyContinue $done
  schtasks /Create /F /TN $SessionTask /TR "`"$cmdFile`"" /SC ONCE /ST 23:59 /RL LIMITED /IT /RU $user | Out-Null
  if ($LASTEXITCODE -ne 0) { throw "schtasks /Create $SessionTask failed" }
  schtasks /Run /TN $SessionTask | Out-Null
  $t = 0
  while (-not (Test-Path $done) -and $t -lt $wait) { Start-Sleep 1; $t++ }
  schtasks /Delete /F /TN $SessionTask | Out-Null
  return (Test-Path $done)
}

$DisplayPs = @'
Add-Type -Namespace LpfQ -Name U -MemberDefinition @"
[DllImport("user32.dll")] public static extern System.IntPtr PostMessage(System.IntPtr h, uint m, System.IntPtr w, System.IntPtr l);
[DllImport("user32.dll")] public static extern void mouse_event(uint f, int x, int y, uint d, System.UIntPtr e);
"@
if ($args[0] -eq 'off') { Start-Sleep 1; [LpfQ.U]::PostMessage([IntPtr]0xFFFF, 0x0112, [IntPtr]0xF170, [IntPtr]2) | Out-Null }
else { [LpfQ.U]::mouse_event(1, 0, 0, 0, [UIntPtr]::Zero) }
'@

function Set-Display([string]$state) {
  $ps1 = Join-Path $Dir 'display.ps1'
  Set-Content -Encoding ASCII $ps1 $DisplayPs
  $cmd = Join-Path $Dir 'display.cmd'
  Set-Content -Encoding ASCII $cmd ("@powershell -NoProfile -NonInteractive -WindowStyle Hidden -ExecutionPolicy Bypass -File `"$ps1`" $state`r`n" +
    "@echo done > `"$cmd.done`"")
  return (Run-InSession $cmd)
}

# Whether the display is asleep, as Windows tracks it for the console (GUID_CONSOLE_DISPLAY_STATE: 0 off, 1 on,
# 2 dimmed), read in the desktop session: registering for the notification delivers the current value at once.
$DisplayStatePs = @'
Add-Type -ReferencedAssemblies System.Windows.Forms -TypeDefinition @"
using System; using System.Runtime.InteropServices; using System.Windows.Forms;
public class LpfDisplayState : NativeWindow {
  [DllImport("user32.dll")] static extern IntPtr RegisterPowerSettingNotification(IntPtr h, ref Guid g, int flags);
  [StructLayout(LayoutKind.Sequential, Pack = 4)] struct PBS { public Guid g; public int len; public int data; }
  public int State = -1;
  public LpfDisplayState() { CreateHandle(new CreateParams()); Guid g = new Guid("6FE69556-704A-47A0-8F24-C28D936FDA47"); RegisterPowerSettingNotification(Handle, ref g, 0); }
  protected override void WndProc(ref Message m) {
    if (m.Msg == 0x218 && (int)m.WParam == 0x8013) { PBS p = (PBS)Marshal.PtrToStructure(m.LParam, typeof(PBS)); State = p.data; }
    base.WndProc(ref m);
  }
}
"@
$w = New-Object LpfDisplayState
$t = 0; while ($w.State -lt 0 -and $t -lt 50) { [System.Windows.Forms.Application]::DoEvents(); Start-Sleep -Milliseconds 100; $t++ }
$names = @{ 0 = 'off'; 1 = 'on'; 2 = 'dimmed'; -1 = 'unknown' }
Set-Content $args[0] $names[$w.State]
'@

function Display-State {
  if (-not (Desktop-User)) { return 'no desktop session' }
  $ps1 = Join-Path $Dir 'dstate.ps1'
  $txt = Join-Path $Dir 'dstate.txt'
  Set-Content -Encoding ASCII $ps1 $DisplayStatePs
  Remove-Item -ErrorAction SilentlyContinue $txt
  $cmd = Join-Path $Dir 'dstate.cmd'
  Set-Content -Encoding ASCII $cmd ("@powershell -NoProfile -NonInteractive -WindowStyle Hidden -ExecutionPolicy Bypass -File `"$ps1`" `"$txt`"`r`n" +
    "@echo done > `"$cmd.done`"")
  if ((Run-InSession $cmd) -and (Test-Path $txt)) { return (Get-Content $txt).Trim() }
  return 'unknown'
}

# --- class B: the manifest and the startup task ---------------------------------------------------------------------

function Save-And-Set-B {
  $man = Read-JsonFile $Manifest
  $entries = @()
  if ($man) { $entries = @($man.registry) }
  foreach ($it in Get-BItems) {
    $known = $entries | Where-Object { $_.path -eq $it.path -and $_.name -eq $it.name }
    if (-not $known) {
      # The original first, on disk, before anything changes
      $k = $it.path
      $missing = @()
      while (-not (Test-Path $k)) { $missing = @($k) + $missing; $k = Split-Path $k }
      $p = Get-ItemProperty -Path $it.path -Name $it.name -ErrorAction SilentlyContinue
      $orig = if ($p) { $p.($it.name) } else { $null }
      $entries += [pscustomobject]@{ path = $it.path; name = $it.name; existed = [bool]$p; value = $orig; kind = $it.kind;
                                     createdKeys = $missing }
      Write-JsonFile $Manifest ([pscustomobject]@{ created = (Get-Date).ToString('s'); boot = (Boot-Time); registry = $entries })
    }
  }
  Register-Restore
  foreach ($it in Get-BItems) {
    if (-not (Test-Path $it.path)) { New-Item -Force -Path $it.path | Out-Null }
    Set-ItemProperty -Path $it.path -Name $it.name -Value $it.value -Type $it.kind
  }
}

function Register-Restore {
  # Saved originals come back at the next startup even if nobody runs undo: SYSTEM, at startup, once
  $tr = "powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass -File $Self -Mode restore$(if ($Test) { ' -Test' })"
  schtasks /Create /F /TN $RestoreTask /TR $tr /SC ONSTART /RU SYSTEM /RL HIGHEST | Out-Null
  if ($LASTEXITCODE -ne 0) { throw "schtasks /Create $RestoreTask failed" }
}

function Restore-B {
  $man = Read-JsonFile $Manifest
  $log = @()
  if ($man) {
    $entries = @($man.registry)
    [array]::Reverse($entries)
    foreach ($e in $entries) {
      if ($e.existed) {
        Set-ItemProperty -Path $e.path -Name $e.name -Value $e.value -Type $e.kind
        $log += "restored $($e.path)\$($e.name) = $($e.value)"
      } else {
        Remove-ItemProperty -Path $e.path -Name $e.name -ErrorAction SilentlyContinue
        $log += "removed $($e.path)\$($e.name) (it did not exist)"
      }
      $keys = @($e.createdKeys)
      [array]::Reverse($keys)
      foreach ($k in $keys) {
        if ($k -and (Test-Path $k) -and -not (Get-ChildItem $k) -and -not ((Get-Item $k).Property)) {
          Remove-Item $k; $log += "removed key $k (quiet mode made it)"
        }
      }
    }
    Remove-Item -Force $Manifest
  }
  if (Task-Exists $RestoreTask) { schtasks /Delete /F /TN $RestoreTask | Out-Null; $log += "deleted task $RestoreTask" }
  return $log
}

# --- class A ----------------------------------------------------------------------------------------------------------

function Apply-A {
  $rt = Read-JsonFile $Runtime
  $boot = Boot-Time
  if ($rt -and $rt.boot -ne $boot) { $rt = $null }   # left from before a restart: nothing of it applies any more
  $stopped = @(); $apps = @(); $display = $null
  if ($rt) { $stopped = @($rt.services); $apps = @($rt.apps); $display = $rt.display }
  if (Want 'services') {
    foreach ($n in $QuietServices) {
      $s = Get-Service $n -ErrorAction SilentlyContinue
      if ($s -and $s.Status -eq 'Running') {
        if ($stopped -notcontains $n) { $stopped += $n }
        Stop-Service -Force $n -ErrorAction SilentlyContinue
      }
    }
  }
  if (Want 'apps') {
    foreach ($n in $QuietApps) {
      foreach ($p in @(Get-CimInstance Win32_Process -Filter "Name='$n.exe'")) {
        if ($p.SessionId -eq 0) { continue }
        if (-not ($apps | Where-Object { $_.name -eq $n })) {
          $apps += [pscustomobject]@{ name = $n; path = $p.ExecutablePath; commandLine = $p.CommandLine }
        }
        Stop-Process -Id $p.ProcessId -Force -ErrorAction SilentlyContinue
      }
    }
  }
  # items: what was asked for ('all', or a list); remote.py calls the machine quiet only when it is 'all'
  $asked = if ($Items) { $Items } else { 'all' }
  if ($rt -and $rt.items -and $rt.items -ne $asked) { $asked = (@($rt.items -split ',') + @($asked -split ',') | Sort-Object -Unique) -join ',' }
  $set = @($asked -split ',')
  if (($set -contains 'all') -or -not ($DefaultItems | Where-Object { $set -notcontains $_ })) { $asked = 'all' }
  Write-JsonFile $Runtime ([pscustomobject]@{ boot = $boot; applied = (Get-Date).ToString('s'); items = $asked; services = $stopped; apps = $apps; display = $display })
  if (Want 'display') {
    $ok = Set-Display 'off'
    $rt2 = Read-JsonFile $Runtime
    $rt2.display = if ($ok) { (Get-Date).ToString('s') } else { 'failed' }
    Write-JsonFile $Runtime $rt2
  }
}

function Undo-A {
  $rt = Read-JsonFile $Runtime
  $log = @()
  if ($rt -and $rt.boot -eq (Boot-Time)) {
    foreach ($n in @($rt.services)) {
      if ($n) { Start-Service $n -ErrorAction SilentlyContinue; $log += "started $n ($((Get-Service $n).Status))" }
    }
    $lines = @()
    foreach ($a in @($rt.apps)) {
      if (-not $a -or -not $a.commandLine) { continue }
      if ($RestartApps -notcontains $a.name) { $log += "$($a.name) comes back by itself or at the next logon"; continue }
      if (Get-Process $a.name -ErrorAction SilentlyContinue) { $log += "$($a.name) is running already"; continue }
      $lines += "start `"`" $($a.commandLine)"
      $log += "started $($a.name): $($a.commandLine)"
    }
    if ($rt.display) { $lines += "@powershell -NoProfile -NonInteractive -WindowStyle Hidden -ExecutionPolicy Bypass -File `"$Dir\display.ps1`" on"; $log += 'display woken' }
    if ($lines.Count -gt 0) {
      $cmd = Join-Path $Dir 'undo.cmd'
      Set-Content -Encoding ASCII $cmd ((@('@echo off') + $lines + @("echo done > `"$cmd.done`"")) -join "`r`n")
      if (-not (Run-InSession $cmd)) { $log += 'the session task did not finish in time' }
    }
  } elseif ($rt) { $log += 'runtime state is from before the last restart: nothing to undo' }
  Remove-Item -ErrorAction SilentlyContinue $Runtime
  return $log
}

# --- status -----------------------------------------------------------------------------------------------------------

function Status {
  $rt = Read-JsonFile $Runtime
  $boot = Boot-Time
  $live = $rt -and $rt.boot -eq $boot
  $man = Read-JsonFile $Manifest
  $task = Task-Exists $RestoreTask
  $svc = [ordered]@{}
  foreach ($n in $QuietServices + @('wuauserv', 'UsoSvc', 'BITS', 'WaaSMedicSvc')) {
    $s = Get-Service $n -ErrorAction SilentlyContinue
    if ($s) { $svc[$n] = "$($s.Status) ($($s.StartType))" }
  }
  $apps = [ordered]@{}
  foreach ($n in $QuietApps) { $apps[$n] = @(Get-Process $n -ErrorAction SilentlyContinue).Count }
  $reg = [ordered]@{}
  foreach ($it in Get-BItems) {
    $p = Get-ItemProperty -Path $it.path -Name $it.name -ErrorAction SilentlyContinue
    $reg["$($it.path)\$($it.name)"] = if ($p) { $p.($it.name) } else { '(absent)' }
  }
  $pending = (Test-Path 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\WindowsUpdate\Auto Update\RebootRequired')
  $quiet = if ($live -and $rt.items -eq 'all') { 'on' } elseif ($live) { "partial ($(if ($rt.items) { $rt.items } else { 'wu' }))" } elseif ($man) { 'partial (wu)' } else { 'off' }
  return [ordered]@{
    quiet = $quiet; appliedAt = $(if ($live) { $rt.applied } else { $null }); boot = $boot
    servicesStoppedByQuiet = $(if ($live) { @($rt.services) } else { @() }); services = $svc
    appsEndedByQuiet = $(if ($live) { @($rt.apps | ForEach-Object { $_.name }) } else { @() }); appsRunning = $apps
    display = (Display-State); displayOffAt = $(if ($live) { $rt.display } else { $null })
    classB = $reg; manifest = $(if ($man) { @($man.registry) } else { @() }); restoreTask = $task
    updateRebootPending = $pending; desktopUser = (Desktop-User)
    processes = @(Get-Process).Count; runningServices = @(Get-Service | Where-Object Status -eq 'Running').Count
  }
}

# --- main -------------------------------------------------------------------------------------------------------------

New-Item -ItemType Directory -Force $Dir | Out-Null
switch ($Mode) {
  'apply' {
    if (Want 'wu') { Save-And-Set-B }
    Apply-A
    $s = Status
  }
  'undo' {
    # -Items: undo only these (services, apps and display go back together; wu is the class B items)
    $a = @(); $b = @()
    if (-not $Items -or (Want 'services') -or (Want 'apps') -or (Want 'display')) { $a = Undo-A }
    if (Want 'wu') { $b = Restore-B }
    $a + $b | ForEach-Object { "undo: $_" }
    $s = Status
  }
  'restore' {
    # The startup task's action: class A is gone with the restart; class B comes back; the task deletes itself
    $log = Restore-B
    # Runtime state from before the restart is stale; when run by hand (a test) the class A items stay as they are
    $rt = Read-JsonFile $Runtime
    if ($rt -and $rt.boot -ne (Boot-Time)) { Remove-Item -ErrorAction SilentlyContinue $Runtime }
    Set-Content -Encoding UTF8 (Join-Path $Dir 'restored.log') ((@((Get-Date).ToString('s')) + $log) -join "`r`n")
    exit 0
  }
  default { $s = Status }
}
if ($Json) { $s | ConvertTo-Json -Depth 5 } else {
  $s.GetEnumerator() | ForEach-Object { '{0,-24} {1}' -f $_.Key, ($_.Value | ConvertTo-Json -Depth 4 -Compress) }
  if ($s.updateRebootPending) {
    'NOTE: a Windows Update restart is pending (RebootRequired=1). Quiet mode only holds it off while a user is logged on; ' +
    'the owner picks when it restarts and logs the desktop user back on. After it: check sshd, tailscale, remote.py test.'
  }
}
