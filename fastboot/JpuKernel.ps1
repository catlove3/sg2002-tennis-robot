# Fixed AKA-00 card and package. Windows PowerShell 5.1, no elevation or raw I/O.
[CmdletBinding()]
param([ValidateSet('Preview','Install','Verify','Restore','Eject','Test')][string]$Action='Preview')
Set-StrictMode -Version Latest
$ErrorActionPreference='Stop'
$ProgressPreference='SilentlyContinue'
$dir=Join-Path $env:LOCALAPPDATA 'aka00-device\fastboot-20261218'
$old='aff8020caa49b4c8e7a11cab1252e0210ef4d7910f51497a057e921b9f459776'
$new='2754783ba628c7eb5be15016bfa7e90aef763acde7b31ef0f3abb55b661d2b48'
$pins=@{
    'starryos.clk'='44051730848476a51afd2a576ac5c1c2861743ccbc5aea19ab454d6850b43fc8'
    'fip.bin'='81d591e9e81e4f585553b2bea79b6135bcc5ca759a3a15d7acefc8613744de16'
    'fip.bak'='67f3e4c27cb06fbd16247051303cbb5cc1c6f7d22589b7c49d82657378a17971'
    'starryos.p2'='69fc18164ce8c250e54a982ebd3ae6e430be8d5b6d510203e85920aa897be67c'
    'starryos.r09'='eb2a21e3aedba1aa9cd3d1061d3750b489e19ea97a27e7518417dd8448a16859'
    'boot_cmd.txt'='e4e1b35c8cce89bda0a70dcb0e1be9792e1b5741ba4892ffd24dcace860eb0dd'
    'aka-00-sg2002.dtb'='15cfedde72d0cdb1d14a60481762b9b6f9adf9de26ae8d892e0dcbc9979951d9'
}
$backup=Join-Path $dir 'camera.uimg'
$candidate=Join-Path $dir 'jpu35.uimg'
function Confirm-File([string]$path,[string]$expected) {
    if ((Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash -ne $expected) {throw "Unexpected bytes in $path"}
}
function Confirm-Reader {
    $d=Get-Disk -Number 1
    $part=@(Get-Partition -DiskNumber 1 | Sort-Object Offset)
    if($d.IsBoot -or $d.IsSystem -or $d.IsOffline -or $d.IsReadOnly -or $d.BusType -ne 'USB' -or
       $d.Size -ne 4026531840 -or $d.PartitionStyle -ne 'MBR' -or $d.LogicalSectorSize -ne 512 -or
       $d.FriendlyName.Trim() -ne 'Generic STORAGE DEVICE' -or (Get-Partition -DriveLetter D).DiskNumber -ne 1 -or
       $part.Count -ne 2 -or $part[0].DriveLetter -ne 'D' -or $part[0].Offset -ne 1MB -or
       $part[0].Size -ne 60MB -or $part[0].MbrType -ne 12 -or $part[1].Offset -ne 61MB -or
       $part[1].Size -ne 100MB -or $part[1].MbrType -ne 131 -or $part[1].DriveLetter -match '[A-Z]') {
        throw 'Wrong disk or partition layout.'
    }
    $device=Get-CimInstance -ClassName Win32_DiskDrive -Filter 'Index=1'
    $parent=(Get-PnpDeviceProperty -InstanceId $device.PNPDeviceID -KeyName DEVPKEY_Device_Parent).Data
    if($device.InterfaceType -ne 'USB' -or -not $device.MediaLoaded -or $parent -notlike 'USB\VID_05E3&PID_0751\*'){
        throw 'Wrong USB reader.'
    }
    foreach($f in $pins.Keys){ Confirm-File (Join-Path 'D:\' $f) $pins[$f] }
    $allowed=@($pins.Keys)+@('starryos.uimg','starryos.cam','System Volume Information','$RECYCLE.BIN')
    if(@(Get-ChildItem 'D:\' -Force | Where-Object {$_.Name -notin $allowed}).Count){throw 'Unknown FAT files.'}
}
function Copy-Staged([string]$src,[string]$dest,[string]$hash) {
    Confirm-File $src $hash
    $inputStream=[IO.File]::OpenRead($src)
    try {
        $stream=[IO.File]::Open($dest,'CreateNew','Write','None')
        try {$inputStream.CopyTo($stream); $stream.Flush($true)} finally {$stream.Dispose()}
    } finally {$inputStream.Dispose()}
    Confirm-File $dest $hash
}
function Set-JpuKernel([string]$root,[bool]$restore) {
    $live=Join-Path $root 'starryos.uimg'
    $saved=Join-Path $root 'starryos.cam'
    $temp=Join-Path $root 'starryos.tmp'
    if (Test-Path -LiteralPath $temp){throw 'Pending transfer, inspect first.'}
    Confirm-File $backup $old
    if ($restore) {
        Confirm-File $live $new
        Confirm-File $saved $old
        $from=$saved; $to=$temp; $expected=$old
    } else {
        Confirm-File $live $old
        if(Test-Path -LiteralPath $saved){throw 'Backup name already occupied.'}
        Copy-Staged $candidate $temp $new
        $from=$temp; $to=$saved; $expected=$new
    }
    # Rename within the volume. Keep the original live until the copy has
    # been flushed, closed, reopened, and independently checked.
    [IO.File]::Move($live,$to)
    try {
        [IO.File]::Move($from,$live)
        Confirm-File $live $expected
    } catch {
        if ([IO.File]::Exists($live)) {[IO.File]::Move($live,$from)}
        [IO.File]::Move($to,$live)
        throw
    }
    if ($restore) {
        Confirm-File $temp $new
        Confirm-File $candidate $new
        [IO.File]::Delete($temp)
    } else {Confirm-File $saved $old}
}
Confirm-File $backup $old
if($Action -eq 'Test'){
    $mock=Join-Path $dir ('mock-'+[Guid]::NewGuid().ToString('N'))
    [void][IO.Directory]::CreateDirectory($mock)
    Copy-Staged $backup (Join-Path $mock 'starryos.uimg') $old
    Set-JpuKernel $mock $false
    Set-JpuKernel $mock $true
    Confirm-File (Join-Path $mock 'starryos.uimg') $old
    Write-Output 'LOCAL_CAMERA_SWAP_AND_RESTORE_OK'
    return
}
Confirm-Reader
$actual=(Get-FileHash -LiteralPath 'D:\starryos.uimg').Hash.ToLowerInvariant()
if($actual -eq $new){Confirm-File 'D:\starryos.cam' $old}
elseif($actual -ne $old -or (Test-Path 'D:\starryos.cam')){throw 'Unexpected current kernel.'}
if($Action -eq 'Preview'){Confirm-File $candidate $new; Write-Output "PREVIEW_OK $actual"; return}
if($Action -eq 'Eject'){
    (New-Object -ComObject Shell.Application).Namespace(17).ParseName('D:').InvokeVerb('Eject')
    foreach($i in 1..20){
        Start-Sleep -Milliseconds 600
        $usb=@(Get-Disk -Number 1 -ErrorAction SilentlyContinue | Where-Object {$_.Size -eq 4026531840})
        if(($usb.Count -eq 0 -or $usb[0].IsOffline) -and -not (Test-Path -LiteralPath 'D:\')){
            Write-Output 'EJECTED'
            return
        }
    }
    throw 'Safe removal has not been confirmed.'
}
if($Action -in @('Install','Restore')){
    Set-JpuKernel 'D:\' ($Action -eq 'Restore')
    Confirm-Reader
}
if($Action -eq 'Restore'){
    Confirm-File 'D:\starryos.uimg' $old
    Write-Output "RESTORED $old"
} else {
    Confirm-File 'D:\starryos.cam' $old
    Confirm-File 'D:\starryos.uimg' $new
    Write-Output "VERIFIED $new"
}
