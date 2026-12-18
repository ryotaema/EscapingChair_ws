param(
    [switch]$Check,
    [switch]$ConnectOnly,
    [switch]$Joy,
    [switch]$NoJoy,
    [switch]$TestJoy,
    [switch]$Voice,
    [switch]$TestVoice,
    [string]$Distro = 'Ubuntu-22.04'
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot
if ($TestVoice) {
    & wsl.exe -d $Distro --cd $root --exec bash tools/start-chair.sh test-voice
    exit $LASTEXITCODE
}
if ($Voice) { Write-Host 'Voice ON' } elseif (!$TestJoy) { Write-Host 'Voice OFF (use Start-Chair.cmd -Voice to enable)' }
$usb = (Get-Command usbipd.exe).Source
$devices = [ordered]@{ Pico = '2E8A:000A'; Innomaker = '0C45:6366' }
if ($TestJoy) { $devices.Clear(); $Joy = $true }
if ($Joy -and $NoJoy) { throw 'Choose either -Joy or -NoJoy' }
if (!$NoJoy) {
    $state = & $usb state
    if ($LASTEXITCODE) { throw 'usbipd state failed' }
    $pad = ($state | ConvertFrom-Json).Devices | Where-Object {
        $_.BusId -and $_.InstanceId -like 'USB\VID_046D&PID_C21D\*'
    }
    if ($Joy -or $pad) {
        $Joy = $true
        $devices.Controller = '046D:C21D'
    }
}

function Find-ChairDevice($name) {
    $pattern = 'USB\VID_' + $devices[$name].Replace(':', '&PID_') + '\*'
    $json = & $usb state
    if ($LASTEXITCODE) { throw 'usbipd state failed' }
    $matchesFound = @(($json | ConvertFrom-Json).Devices | Where-Object {
        $_.BusId -and $_.InstanceId -like $pattern
    })
    if ($matchesFound.Count -ne 1) { throw "Expected one $name ($($devices[$name])), found $($matchesFound.Count)" }
    return $matchesFound[0]
}

$wslArgs = @('-d', $Distro, '--cd', $root, '--exec', 'bash', 'tools/start-chair.sh')
$mode = if ($Joy) { 'true' } else { 'false' }
$voiceMode = if ($Voice) { 'true' } else { 'false' }
foreach ($name in $devices.Keys) {
    $dev = Find-ChairDevice $name
    Write-Host "$name $($dev.BusId) shared=$([bool]$dev.PersistedGuid) attached=$([bool]$dev.ClientIPAddress)"
}
if (!$TestJoy) { & wsl.exe @wslArgs preflight $mode $voiceMode }
if (!$TestJoy -and $LASTEXITCODE) { throw 'WSL preflight failed' }
if ($Check) { exit 0 }

foreach ($name in $devices.Keys) {
    $dev = Find-ChairDevice $name
    if ($dev.ClientIPAddress) { continue }
    if (!$dev.PersistedGuid) {
        Write-Host "Requesting administrator access to share $name"
        $proc = Start-Process -FilePath $usb -ArgumentList @('bind','--hardware-id',$devices[$name]) -Verb RunAs -Wait -PassThru
        if ($proc.ExitCode) { throw "Cannot share $name" }
    }
    & $usb attach --wsl $Distro --hardware-id $devices[$name]
    if ($LASTEXITCODE) { throw "Cannot attach $name" }
}
$action = if ($TestJoy) { 'test-joy' } elseif ($ConnectOnly) { 'verify' } else { 'launch' }
& wsl.exe @wslArgs $action $mode $voiceMode
exit $LASTEXITCODE
