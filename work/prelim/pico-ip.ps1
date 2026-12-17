# Runs only for the lifetime of the field panel on the specified Wi-Fi adapter.
param([Parameter(Mandatory)][int]$WifiIndex,[Parameter(Mandatory)][int]$PanelId)
$ErrorActionPreference='Stop'
function Test-CarLink {
    if (-not (Get-Process -Id $PanelId -ErrorAction SilentlyContinue)) {return $false}
    $nic=[Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces() |
        Where-Object { $_.NetworkInterfaceType -eq 'Wireless80211' -and
            $_.OperationalStatus -eq 'Up' -and $_.GetIPProperties().GetIPv4Properties().Index -eq $WifiIndex }
    if (-not $nic) {return $false}
    $lines=@(& netsh.exe wlan show interfaces | Where-Object {$_ -match '^\s*SSID\s*:'})
    return ($lines.Count -eq 1 -and $lines[0] -match '^\s*SSID\s*:\s*PicoClaw-Car\s*$')
}
if (-not (Test-CarLink)) {exit 2}
$iface=Get-NetIPInterface -AddressFamily IPv4 -InterfaceIndex $WifiIndex -PolicyStore ActiveStore
if ($iface.Dhcp -ne 'Enabled') {exit 3}
$old=Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $WifiIndex -PolicyStore ActiveStore -ErrorAction SilentlyContinue
if ($old | Where-Object {$_.IPAddress -notmatch '^(169\.254\.|192\.168\.50\.2$|0\.0\.0\.0$)'}) {exit 4}
if (-not (Test-CarLink)) {exit 2}
try {
    # Scope the address to this boot. No DNS or default route through the robot.
    & netsh.exe interface ipv4 set address "name=$WifiIndex" source=static address=192.168.50.2 mask=255.255.255.0 gateway=none store=active | Out-Null
    if ($LASTEXITCODE -ne 0) {throw "Could not assign car address"}
    Start-Sleep -Seconds 2
    while (Test-CarLink) {Start-Sleep -Seconds 1}
} finally {
    & netsh.exe interface ipv4 set address "name=$WifiIndex" source=dhcp store=active | Out-Null
}
