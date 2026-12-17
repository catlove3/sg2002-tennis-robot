# Run in a child scope with synthetic adapter and route data only.
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'field.ps1')
$adapter = @([pscustomobject]@{ifIndex=5;Name='WLAN'})
$bt = [pscustomobject]@{ifIndex=6; HardwareInterface=$false; Status='Disconnected'; PhysicalMediaType='BlueTooth'; InterfaceDescription='Bluetooth Device (Personal Area Network)'}
$primary = [pscustomobject]@{ifIndex=5;Status='Up';NdisPhysicalMedium=9}
$wired = [pscustomobject]@{ifIndex=8;Status='Up';HardwareInterface=$true;PhysicalMediaType='802.3'}
$vpn = [pscustomobject]@{ifIndex=20;Status='Up';HardwareInterface=$false;PhysicalMediaType='Unspecified'}
$mobile = [pscustomobject]@{InterfaceIndex=6;InterfaceMetric=65;RouteMetric=0;NextHop='172.20.10.1';InterfaceAlias='Mobile'}
$car = [pscustomobject]@{InterfaceIndex=5;InterfaceMetric=45;RouteMetric=0;NextHop='192.168.50.1';InterfaceAlias='WLAN'}
function Get-NetAdapter { $primary,$bt,$vpn,$wired }
function Get-NetRoute {
    param($InterfaceIndex)
    if ($InterfaceIndex -eq 5) { return $car }
    $mobile,$car
    [pscustomobject]@{InterfaceIndex=20;RouteMetric=1;InterfaceMetric=1;NextHop='192.0.2.1'}
    [pscustomobject]@{InterfaceIndex=8;RouteMetric=1;InterfaceMetric=1;NextHop='192.0.2.2'}
}
function Write-LinkEvent([string]$message) {}
# Never invoke an executable or modify the machine's routing table.
function Start-Process {
    param($FilePath,$ArgumentList,$Verb,[switch]$PassThru,[switch]$Wait)
    if ($ArgumentList[-1] -ne 'Set-NetRoute -InterfaceIndex 5 -DestinationPrefix 0.0.0.0/0 -NextHop 192.168.50.1 -RouteMetric 5000 -PolicyStore ActiveStore -Confirm:$false -ErrorAction Stop') {throw 'Wrong route'}
    if ($car.RouteMetric -eq 5000) {throw 'Redundant priority change'}
    $car.RouteMetric=5000
    [pscustomobject]@{ExitCode=0}
}
if (Get-PicoUplink) {throw 'Missing wireless uplink'}
$bt.Status='Up'
$link = Get-PicoUplink
if ($link.InterfaceIndex -ne 6) {throw 'Did not select Bluetooth PAN'}
Set-PicoGatewayPriority $link
if($car.RouteMetric -ne 5000 -or $mobile.RouteMetric -ne 0){throw 'Wrong priority'}
Set-PicoGatewayPriority $link
$bt.Status='Disconnected'
if (Get-PicoUplink) {throw 'Stale uplink'}
if ((Get-PicoSyncFailure 1 '[Errno 101] Network is unreachable') -notmatch '101') {throw 'Network diagnostics'}
if ((Get-PicoSyncFailure 1 '[Errno 111] Connection refused') -notmatch '9443.*111') {throw 'Service diagnostics'}
if ((Get-PicoSyncFailure 1 '[Errno 113] No route to host') -notmatch '192\.168\.50\.1.*113') {throw 'Host diagnostics'}
if ((Get-PicoSyncFailure 1 'TLS error') -notmatch 'TLS error') {throw 'Missing service error'}
Write-Output 'FIELD_MOCK_OK'
