[CmdletBinding()]
param([ValidateSet('panel','updatepanel','status','check','preview','test','field','fieldcheck')][string]$Mode='preview')
$ErrorActionPreference='Stop'
[Console]::OutputEncoding=[System.Text.Encoding]::UTF8
$wsl=Join-Path $env:WINDIR 'System32\wsl.exe'
# Select the client once, before any request. Never retry a motion command.
$windowsPython=$null
$base=$null
try {
    $ErrorActionPreference='Continue'
    $lines=@(& $wsl -d Ubuntu --cd / --exec /usr/bin/printenv HOME 2>$null)
    if($LASTEXITCODE -eq 0) {
        $homes=@($lines | Where-Object { $_ -match '^/home/[a-zA-Z0-9._-]+$' })
        if($homes.Count -eq 1){$base=$homes[0]}
    }
} finally { $ErrorActionPreference='Stop' }
if($base) {
    $client="$base/os/phase2/work/prelim/pit.py"
} else {
    $windowsPython=Join-Path $env:LOCALAPPDATA 'Programs\Python\Python311\python.exe'
    $login=Split-Path $env:USERPROFILE -Leaf
    $client="\\wsl.localhost\Ubuntu\home\$login\os\phase2\work\prelim\pit.py"
    if(-not (Test-Path -LiteralPath $windowsPython -PathType Leaf) -or
       -not (Test-Path -LiteralPath $client -PathType Leaf)) {
        throw '无法启动 Ubuntu，备用 Windows Python 或小车程序也不可用。请检查 Ubuntu 共享目录。'
    }
    Write-Host '已改用 Windows Python 运行小车控制，沿用原配对。'
}
$ap='PicoClaw-Car'
function Write-LinkEvent([string]$message) {
    $line=(Get-Date -Format 'HH:mm:ss')+' '+$message
    Write-Host $line
    try {Add-Content -LiteralPath (Join-Path $PSScriptRoot 'pico-link.log') -Value $line -Encoding UTF8} catch {}
}
function Invoke-Pico([string]$op) {
    if ($op -in 'run-now','approach-now') {
        if ($windowsPython) {
            & $windowsPython -E -s -X utf8 -u -B $client $op | Out-Host
        } else {
            & $wsl -d Ubuntu --exec /usr/bin/python3 -u -B $client $op | Out-Host
        }
    } elseif ($op -in 'sync','status') {
        # Only these read-only requests may be retried during startup.
        $saved=$ErrorActionPreference
        try {
            $ErrorActionPreference='Continue'
            if ($windowsPython) {
                $lines=@(& $windowsPython -E -s -X utf8 -u -B $client $op 2>&1)
            } else {
                $lines=@(& $wsl -d Ubuntu --exec /usr/bin/timeout 12s /usr/bin/python3 -u -B $client $op 2>&1)
            }
            $code=$LASTEXITCODE
        } finally { $ErrorActionPreference=$saved }
        if ($code -eq 0) {
            $lines | Out-Host
            return $true
        }
        $detail=$lines -join ' '
        if ($op -eq 'status') {
            $script:statusDetail=$detail
            $script:waitingForService=$detail -match '\[(Errno (111|101)|WinError (10061|10051|10065))\]'
            if(-not $script:waitingForService){$lines | Out-Host}
        } else {
            $script:syncFailure=Get-PicoSyncFailure $code $detail
        }
        return $false
    } elseif ($windowsPython) {
        if ($op -eq 'update') {
            Write-Host '备用模式不支持更新程序。已保留卡上的版本。'
            return $false
        }
        & $windowsPython -E -s -X utf8 -u -B $client $op | Out-Host
    } else {
        & $wsl -d Ubuntu --exec /usr/bin/timeout 150s /usr/bin/python3 -u -B $client $op | Out-Host
    }
    return $LASTEXITCODE -eq 0
}
Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
using System.ComponentModel;
using System.Text;
public static class WifiAka {
 [DllImport("wlanapi.dll")] static extern uint WlanOpenHandle(uint version,IntPtr zero,out uint actual,out IntPtr handle);
 [DllImport("wlanapi.dll")] static extern uint WlanCloseHandle(IntPtr handle,IntPtr zero);
 [DllImport("wlanapi.dll")] static extern uint WlanScan(IntPtr handle,ref Guid id,byte[] name,IntPtr options, IntPtr zero);
 [DllImport("wlanapi.dll")] static extern uint WlanGetNetworkBssList(IntPtr handle,ref Guid id,byte[] name,int type,bool encrypted,IntPtr zero,out IntPtr list);
 [DllImport("wlanapi.dll")] static extern void WlanFreeMemory(IntPtr mem);

 [DllImport("wlanapi.dll")] static extern uint WlanQueryInterface(IntPtr h,ref Guid id,int op,IntPtr unused,out uint size,out IntPtr info,out int type);
 [StructLayout(LayoutKind.Sequential,CharSet=CharSet.Unicode)]
 struct Params {public int mode;[MarshalAs(UnmanagedType.LPWStr)] public string profile;public IntPtr ssid,bssid;public int type;public uint flags;}
 [DllImport("wlanapi.dll")] static extern uint WlanConnect(IntPtr h,ref Guid id,ref Params p,IntPtr zero);
 static void Ok(uint value) { if(value!=0)throw new Win32Exception((int)value); }
 public static string Current(Guid id,bool profile) {
  IntPtr h,info;uint size,v;int kind;
  Ok(WlanOpenHandle(2,IntPtr.Zero,out v,out h));
  try {
   if(WlanQueryInterface(h,ref id,7,IntPtr.Zero,out size,out info,out kind)!=0)return "";
   try {
    if(size<556||Marshal.ReadInt32(info)!=1)return "";
    if(profile) return Marshal.PtrToStringUni(IntPtr.Add(info,8),256).TrimEnd('\0');
    int n=Marshal.ReadInt32(info,520);
    if(n<1||n>32)return "";
    var b=new byte[n]; Marshal.Copy(IntPtr.Add(info,524),b,0,n);
    return Encoding.ASCII.GetString(b);
   } finally {WlanFreeMemory(info);}
  } finally {WlanCloseHandle(h,IntPtr.Zero);}
 }
 public static void Switch(Guid id,string previous) {
  IntPtr h;uint v;Ok(WlanOpenHandle(2,IntPtr.Zero,out v,out h));
  Params p=new Params();p.type=1;
  try {
   if(String.IsNullOrEmpty(previous)){
    var data=new byte[36];var s=Encoding.ASCII.GetBytes("PicoClaw-Car");data[0]=(byte)s.Length;Array.Copy(s,0,data,4,s.Length);
    p.mode=3;p.ssid=Marshal.AllocHGlobal(36);Marshal.Copy(data,0,p.ssid,36);
   } else {p.mode=0;p.profile=previous;}
   Ok(WlanConnect(h,ref id,ref p,IntPtr.Zero));
  } finally {if(p.ssid!=IntPtr.Zero)Marshal.FreeHGlobal(p.ssid);WlanCloseHandle(h,IntPtr.Zero);}
 }
 public static string Check(Guid id) {
  IntPtr h; uint v;
  uint e=WlanOpenHandle(2,IntPtr.Zero,out v,out h); if(e!=0) throw new Win32Exception((int)e);
  try {
   var data=new byte[36];var s=Encoding.ASCII.GetBytes("PicoClaw-Car");data[0]=(byte)s.Length;Array.Copy(s,0,data,4,s.Length);
   e=WlanScan(h,ref id,data,IntPtr.Zero,IntPtr.Zero);
   if(e!=0) return "refresh_error="+e;
   System.Threading.Thread.Sleep(4200);
   IntPtr list;
   e=WlanGetNetworkBssList(h,ref id,data,1,false,IntPtr.Zero,out list);
   if(e!=0)return "lookup_error="+e;
   try {return "PicoClaw-Car matches="+Marshal.ReadInt32(list,4);}
   finally {WlanFreeMemory(list);}
  } finally {WlanCloseHandle(h,IntPtr.Zero);}
 }
}
'@
$adapter=@(Get-NetAdapter -Physical | Where-Object {
    $_.Status -in 'Up','Disconnected' -and ($_.NdisPhysicalMedium -eq 9 -or $_.PhysicalMediaType -eq 'Native 802.11' -or $_.InterfaceDescription -match 'Wi-Fi|Wireless|802.11|WLAN')
})
if($adapter.Count -gt 1 -and $Mode -in 'field','fieldcheck'){
    $onCar=@($adapter | Where-Object {[WifiAka]::Current([guid]$_.InterfaceGuid,$false) -eq $ap})
    if($onCar.Count -eq 1){$adapter=$onCar}
    else {$adapter=@($adapter | Where-Object Status -eq 'Disconnected')}
}
if($adapter.Count -ne 1){throw '需要一块可用于连接小车的 Wi-Fi 网卡。'}
$id=[guid]$adapter[0].InterfaceGuid
function Test-PicoAddress {
    if([WifiAka]::Current($id,$false) -ne $ap){return $false}
    foreach($nic in [Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces()) {
        if($nic.Id -eq $id.ToString('B') -and $nic.OperationalStatus -eq 'Up'){
            foreach($ip in $nic.GetIPProperties().UnicastAddresses) {
                if($ip.Address.ToString() -eq '192.168.50.2'){return $true}
            }
        }
    }
    return $false
}
function Connect-Pico([int]$Attempts=2) {
    if(Test-PicoAddress){return $true}
    for($attempt=1;$attempt -le $Attempts;$attempt++){
        $found=[WifiAka]::Check($id)
        Write-LinkEvent "扫描 $attempt  $found"
        if($found -eq 'PicoClaw-Car matches=0'){continue}
        if($found -ne 'PicoClaw-Car matches=1'){
            Write-LinkEvent '没有找到唯一的小车热点，未连接。'
            return $false
        }
        if([WifiAka]::Current($id,$false) -ne $ap) {
            Write-LinkEvent '正在连接 PicoClaw-Car'
            [WifiAka]::Switch($id,'')
        }
        foreach($tick in 1..24) {
            Start-Sleep -Milliseconds 400
            if(Test-PicoAddress){
                Write-LinkEvent '已连上小车热点，已获取 192.168.50.2'
                Start-Sleep -Milliseconds 650
                return $true
            }
        }
        if ([WifiAka]::Current($id,$false) -eq $ap) {Write-LinkEvent '已经连上热点，等待小车分配地址。'}
        else {Write-LinkEvent 'Windows 未能连上热点。'}
    }
    if($found -eq 'PicoClaw-Car matches=0'){Write-LinkEvent '搜不到 PicoClaw-Car。等小车开机后按 S 重连。'}
    else {Write-LinkEvent '尚未取得小车连接，请按 S 重连。'}
    return $false
}
function Read-PicoStatus {
    if(-not (Connect-Pico)){return $false}
    $waiting=$false
    foreach ($retry in 0..6) {
        if ($retry -gt 0) {
            Start-Sleep -Seconds 1
            if (-not (Test-PicoAddress)) {break}
        }
        $script:waitingForService=$false
        if(Invoke-Pico 'status'){Write-LinkEvent '已连上配对小车。';return $true}
        if ($script:waitingForService) {
            if (-not $waiting) {Write-LinkEvent '小车热点已连接，等待网络和控制端口 9443 就绪。'}
            $waiting=$true
        } elseif ($retry -gt 0) {break}
    }
    if ($script:statusDetail -match '\[Errno 111\]') {
        Write-LinkEvent '小车控制端口 9443 拒绝连接（111）。尚未进入配对，按 S 重新读取。'
    } elseif ($script:statusDetail -match '\[Errno 101\]') {
        Write-LinkEvent '电脑还没有通往小车的网络路径（101）。按 S 重连。'
    } else {
        Write-LinkEvent '没有读到小车状态。请按 S 重连。'
    }
    return $false
}
$prev=[WifiAka]::Current($id,$true)
$already=[WifiAka]::Current($id,$false) -eq $ap
if($Mode -eq 'preview'){
    if(-not (Invoke-Pico 'preview')){throw 'Local check failed'}
    'PANEL_LOCAL_OK'
    return
}
if($Mode -eq 'check'){[WifiAka]::Check($id);return}
$ops=@{R='run-now';M='manual';B='auto';S='status';G='log';L='look';P='probe';V='version';U='update'}
if($Mode -in 'field','fieldcheck') {
    . (Join-Path $PSScriptRoot 'field.ps1')
    if($Mode -eq 'fieldcheck') {
        Show-PicoLinks
        return
    }
}
try {
    if($Mode -eq 'field'){
        Start-PicoField
        return
    }
    $ready=Read-PicoStatus
    if($Mode -notin 'panel','updatepanel'){
        if(-not $ready){throw 'PicoClaw-Car offline'}
        if($Mode -eq 'test' -and -not (Invoke-Pico 'version')){throw 'Version failed'}
        return
    }
    $installed=($Mode -ne 'updatepanel')
    if($ready -and -not $installed) {
        Write-LinkEvent '正在安装已测试的初赛程序。请勿断电。'
        $installed=Invoke-Pico 'update'
        if($installed){Write-LinkEvent '车端已核验新版。摆好球，车和机械臂周围留空，按 R 回车跑一轮。'}
        else {Write-LinkEvent '更新未确认。按 U 核对并更新，按 Q 恢复电脑网络。'}
    }
    while($true) {
        if (-not [Console]::IsInputRedirected) {
            while ([Console]::KeyAvailable) {[void][Console]::ReadKey($true)}
        }
        Write-Host ''
        Write-Host 'S 重连/状态   R 立即跑一轮   M 开机待机   B 开机自动跑'
        Write-Host 'G 日志   L 原地看球   P 设备检查   V 版本   U 更新程序   Q 退出并恢复网络'
        $line=Read-Host '输入字母，回车执行'
        if($null -eq $line){break}
        $key=$line.Trim().ToUpperInvariant()
        if($key -eq 'Q'){break}
        if(-not $ops.ContainsKey($key)){continue}
        if($key -eq 'S' -or -not $ready -or -not (Test-PicoAddress)){
            $ready=Read-PicoStatus
            if($key -ne 'S'){Write-LinkEvent '本次只检查连接，未发出原指令。连接正常后请重新输入。'}
            continue
        }
        $op=$ops[$key]
        if(-not $installed -and $key -in 'R','B'){
            Write-LinkEvent '尚未核对新版，先按 U 更新。'
            continue
        }
        $done=Invoke-Pico $op
        if($key -eq 'U' -and $done){
            $installed=$true
            Write-LinkEvent '新版已核验。场地清空后按 R 回车跑一轮。'
        }
        if(-not $done){
            if($key -eq 'R'){Write-LinkEvent '本轮未完成。请看上方停止原因。'}
            else {Write-LinkEvent '指令未完成。按 S 查状态，按 G 取日志。'}
            $ready=Test-PicoAddress
        }
        if($key -eq 'R'){
            Write-LinkEvent '已结束等待，未重复发车。按 Q 回车恢复电脑网络，方便继续排查。'
        }
    }
} finally {
    if(-not $already -and $prev -and [WifiAka]::Current($id,$true) -cne $prev) {
        [WifiAka]::Switch($id,$prev)
        foreach($tick in 1..22){Start-Sleep -Milliseconds 500;if([WifiAka]::Current($id,$true) -ceq $prev){break}}
        Write-LinkEvent ('已恢复原网络 '+([WifiAka]::Current($id,$true) -ceq $prev))
    }
}
