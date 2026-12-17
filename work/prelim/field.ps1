# Dot-sourced by panel.ps1. Keep the R09 pairing and command protocol unchanged.
function Get-PicoUplink {
    $lan = @(Get-NetAdapter | Where-Object {
        $_.ifIndex -ne $adapter[0].ifIndex -and $_.Status -eq 'Up' -and
        ($_.PhysicalMediaType -eq 'BlueTooth' -or $_.InterfaceDescription -match 'Bluetooth.*(Personal Area Network|PAN)|BTHPAN|蓝牙' -or
         $_.NdisPhysicalMedium -eq 9 -or $_.PhysicalMediaType -eq 'Native 802.11')
    } | ForEach-Object { $_.ifIndex })
    if (-not $lan.Count) { return }
    Get-NetRoute -AddressFamily IPv4 -DestinationPrefix '0.0.0.0/0' -PolicyStore ActiveStore -ErrorAction SilentlyContinue |
        Where-Object { $_.InterfaceIndex -in $lan -and $_.NextHop -ne '192.168.50.1' } |
        Sort-Object { [int]$_.RouteMetric + [int]$_.InterfaceMetric } |
        Select-Object -First 1
}

function Show-PicoLinks {
    $link = Get-PicoUplink
    Write-Host ('小车网卡  ' + $adapter[0].Name)
    if ($link) {
        Write-Host ('独立上网线路  ' + $link.InterfaceAlias)
    } else {
        Write-Host '请在手机上打开蓝牙网络共享，在电脑的设备设置里加入手机的个人局域网 (PAN)。'
    }
    Write-Host 'FIELD_CHECK_ONLY'
}

function Set-PicoGatewayPriority($link) {
    # The car advertises itself as the DHCP router. Preserve its local /24.
    $index = [int]$adapter[0].ifIndex
    $carRoute = Get-NetRoute -InterfaceIndex $index -DestinationPrefix '0.0.0.0/0' -NextHop '192.168.50.1' -PolicyStore ActiveStore -ErrorAction SilentlyContinue
    if (-not $carRoute) { return }
    $cost = [int]$link.RouteMetric + [int]$link.InterfaceMetric
    if (([int]$carRoute.RouteMetric + [int]$carRoute.InterfaceMetric) -gt $cost) { return }
    Write-LinkEvent 'Windows 正在优先使用小车网关。本次连接需要临时调低它的优先级。'
    # Only this exact DHCP route, never the Internet adapter, a profile or DNS.
    $cmd = "Set-NetRoute -InterfaceIndex $index -DestinationPrefix 0.0.0.0/0 -NextHop 192.168.50.1 -RouteMetric 5000 -PolicyStore ActiveStore -Confirm:`$false -ErrorAction Stop"
    $proc = Start-Process -FilePath "$PSHOME\powershell.exe" -ArgumentList @('-NoProfile','-NonInteractive','-Command',$cmd) -Verb RunAs -PassThru -Wait
    if ($proc.ExitCode -ne 0) { throw '未能调整小车网关，请检查手机蓝牙网络共享。' }
    $after = Get-NetRoute -InterfaceIndex $index -DestinationPrefix '0.0.0.0/0' -NextHop '192.168.50.1' -PolicyStore ActiveStore -ErrorAction SilentlyContinue
    if ($after -and (([int]$after.RouteMetric + [int]$after.InterfaceMetric) -le $cost)) {
        throw '小车网关仍然优先，请检查上网线路。'
    }
}

function Get-PicoSyncFailure([int]$code,[string]$detail) {
    if ($detail -match '\[Errno 101\]') {return '电脑还没有通往小车的网络路径（101）。'}
    if ($detail -match '\[Errno 111\]') {return '小车控制端口 9443 拒绝连接（111），还没进入配对。'}
    if ($detail -match '\[Errno 113\]') {return '小车热点已连上，但访问不到 192.168.50.1（113）。检查小车是否开机。'}
    if ($code -eq 124 -or $detail -match 'timed out') {return '读取小车状态超时。运行中的车要等本轮结束后才能回复。'}
    if ($detail) {return '小车状态读取失败。'+$detail}
    return ('小车状态读取失败，退出码 '+$code)
}

function Connect-PicoField {
    if (Connect-Pico -Attempts 1) {return $true}
    if ([WifiAka]::Current($id,$false) -ne $ap) {return $false}
    if (Test-PicoAddress) {return $true}
    if ($script:addressHelper -and -not $script:addressHelper.HasExited) {return $false}
    if ($script:lastAddressTry -and ([datetime]::Now - $script:lastAddressTry).TotalSeconds -lt 60) {return $false}
    $script:lastAddressTry=[datetime]::Now
    $ipScript=Join-Path $PSScriptRoot 'pico-ip.ps1'
    Write-LinkEvent '小车没有分配地址，临时为 Wi-Fi 设置 192.168.50.2，离开小车网络自动恢复。'
    $argsIp=@('-NoProfile','-NonInteractive','-ExecutionPolicy','RemoteSigned','-File',('"'+$ipScript+'"'),'-WifiIndex',[int]$adapter[0].ifIndex,'-PanelId',$PID)
    $script:addressHelper=Start-Process -FilePath "$PSHOME\powershell.exe" -ArgumentList $argsIp -PassThru -Verb RunAs -WindowStyle Minimized
    foreach ($tick in 1..24) {
        Start-Sleep -Milliseconds 400
        if ($script:addressHelper.HasExited) {
            Write-LinkEvent ('临时地址设置未完成，退出码 '+$script:addressHelper.ExitCode)
            return $false
        }
        if (Test-PicoAddress) {Write-LinkEvent '小车 Wi-Fi 临时地址已生效。';return $true}
    }
    return $false
}

function Start-PicoField {
    Write-Host '小车双网    手机蓝牙提供互联网，电脑 Wi-Fi 连接小车'
    Write-Host '每隔几秒自动检查连接、保存新一轮日志。重连不会发车或更新程序。'
    Write-Host 'R 回车跑一轮   S 状态   V 版本   G 日志   P 设备   L 看球   U 更新   M 待机   B 开机跑   Q 退出'
    Write-Host 'C 打开蓝牙设备设置。选手机的个人局域网 (PAN)，点加入，选接入点，再点连接。'
    if (-not (Get-PicoUplink)) { Start-Process 'ms-settings:connecteddevices' }
    $next = [datetime]::MinValue
    $ready = $false
    $display = ''
    $typed = ''
    while ($true) {
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq 'Q') { return }
            if ($key.Key -eq 'C') {
                $typed = ''
                Start-Process 'ms-settings:connecteddevices'
                continue
            }
            if ($key.Key -eq 'Enter') {
                $op = $ops[$typed]
                $typed = ''
                if ($op) {
                    if ($ready -and (Test-PicoAddress)) {
                        $done = Invoke-Pico $op
                        if (-not $done) { Write-LinkEvent '本次命令未完成，继续收取状态，不会重发命令。' }
                    } else { Write-LinkEvent '还未连接。本次指令未发送。' }
                    $next = [datetime]::MinValue
                }
            } else {
                $typed = $key.KeyChar.ToString().ToUpperInvariant()
                if ($ops.ContainsKey($typed)) { Write-Host ("按回车执行 " + $typed) }
            }
            continue
        }
        if ([datetime]::Now -lt $next) { Start-Sleep -Milliseconds 120; continue }
        $link = Get-PicoUplink
        $wasReady = $ready
        $ready = $false
        if (-not $link) {
            $message = '等待手机蓝牙提供互联网，保留当前 Wi-Fi。按 C 打开设备设置。'
            if ($prev -and -not $already -and [WifiAka]::Current($id,$false) -eq $ap) {
                [WifiAka]::Switch($id,$prev)
                Write-LinkEvent '手机蓝牙已断开，正在恢复原 Wi-Fi。'
            }
        } elseif (-not (Connect-PicoField)) {
            $message = '正在等小车热点。'
        } else {
            Set-PicoGatewayPriority $link
            $ready = Invoke-Pico 'sync'
            if ($ready) {
                $message = '上网线路 ' + $link.InterfaceAlias + '    小车已连接，自动收取日志中。'
            } else {
                $message = $script:syncFailure
            }
        }
        if (-not $ready -or -not $wasReady) { $typed = '' }
        if ($message -ne $display) { Write-LinkEvent $message; $display = $message }
        $next = [datetime]::Now.AddSeconds(4)
    }
}
