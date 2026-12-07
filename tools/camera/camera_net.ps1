# Assign 192.168.1.100/24 to the USB NIC (Ethernet 2 / ifIndex 19),
# sweep the subnet, and locate the camera. Run as Administrator.
#   .\camera_net.ps1          apply + scan
#   .\camera_net.ps1 -Restore revert to DHCP
# NOTE: keep this file pure ASCII. Windows PowerShell 5.1 reads .ps1 as ANSI
# when there is no BOM, so any non-ASCII byte breaks parsing.
param([switch]$Restore)

$ErrorActionPreference = 'Continue'
$ifIndex = 19
$log = 'D:\Embedded\lianghua\tools\camera_net.log'
$target = '192.168.1.10'

function W($m) {
    $m | Tee-Object -FilePath $log -Append | Out-Null
    Write-Host $m
}

Set-Content -Path $log -Value ("=== " + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + " ===") -Encoding ASCII

if ($Restore) {
    W "Restoring Ethernet 2 to DHCP ..."
    Remove-NetRoute     -InterfaceIndex $ifIndex -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
    Remove-NetIPAddress -InterfaceIndex $ifIndex -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
    Set-NetIPInterface  -InterfaceIndex $ifIndex -Dhcp Enabled -ErrorAction SilentlyContinue
    Set-NetIPInterface  -InterfaceIndex $ifIndex -InterfaceMetric 35 -ErrorAction SilentlyContinue
    # Adapter name is localised ("Ethernet 2" on EN, "Ethernet 2" -> Chinese on zh-CN),
    # so look it up by index instead of hardcoding a name.
    $nicName = (Get-NetAdapter -InterfaceIndex $ifIndex).Name
    ipconfig /renew $nicName | Out-Null
    W "Restored."
    exit 0
}

# ---- 1. static address ----
W "Configuring Ethernet 2 -> 192.168.1.100/24"
Remove-NetRoute     -InterfaceIndex $ifIndex -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
Remove-NetIPAddress -InterfaceIndex $ifIndex -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
Set-NetIPInterface  -InterfaceIndex $ifIndex -Dhcp Disabled -ErrorAction SilentlyContinue
New-NetIPAddress    -InterfaceIndex $ifIndex -IPAddress 192.168.1.100 -PrefixLength 24 -ErrorAction SilentlyContinue | Out-Null
# Let the wired NIC win during the scan so ARP really goes out on that cable.
# Step 5 raises the metric again so WiFi keeps the internet route.
Set-NetIPInterface  -InterfaceIndex $ifIndex -InterfaceMetric 25 -ErrorAction SilentlyContinue
Start-Sleep -Milliseconds 500

Get-NetIPAddress -InterfaceIndex $ifIndex -AddressFamily IPv4 |
    Select-Object IPAddress, PrefixLength, PrefixOrigin | Format-Table -AutoSize |
    Out-String | ForEach-Object { W $_ }

# ---- 2. parallel ping sweep ----
W "Sweeping 192.168.1.1-254 ..."
$tasks = @()
foreach ($i in 1..254) {
    $ping = New-Object System.Net.NetworkInformation.Ping
    $tasks += [pscustomobject]@{
        IP   = "192.168.1.$i"
        Task = $ping.SendPingAsync("192.168.1.$i", 900)
    }
}
$all = $tasks | ForEach-Object { $_.Task }
try { [Threading.Tasks.Task]::WaitAll($all) } catch {}

$alive = @()
foreach ($t in $tasks) {
    try {
        if ($t.Task.Status -eq 'RanToCompletion' -and $t.Task.Result.Status -eq 'Success') {
            $alive += [pscustomobject]@{ IP = $t.IP; RTT = $t.Task.Result.RoundtripTime }
        }
    } catch {}
}
if ($alive.Count -eq 0) {
    W "  no host answered ICMP (camera may block ping)"
} else {
    $alive | Format-Table -AutoSize | Out-String | ForEach-Object { W $_ }
}

# ---- 3. ARP neighbours: devices that block ICMP still show up here ----
W "ARP neighbours on Ethernet 2:"
$neigh = Get-NetNeighbor -InterfaceIndex $ifIndex -AddressFamily IPv4 -ErrorAction SilentlyContinue |
         Where-Object { $_.State -in @('Reachable', 'Stale', 'Delay', 'Probe') }
if ($neigh) {
    $neigh | Select-Object IPAddress, LinkLayerAddress, State |
        Format-Table -AutoSize | Out-String | ForEach-Object { W $_ }
} else {
    W "  (empty)"
}

# ---- 4. port probe ----
function Test-Port($ip, $port, $timeoutMs = 600) {
    $c = New-Object System.Net.Sockets.TcpClient
    try {
        $ar = $c.BeginConnect($ip, $port, $null, $null)
        if ($ar.AsyncWaitHandle.WaitOne($timeoutMs, $false) -and $c.Connected) { return $true }
        return $false
    } catch {
        return $false
    } finally {
        $c.Close()
    }
}

$ports = 80, 443, 554, 8000, 8080, 8443, 8899, 34567, 37777, 5000, 9000
$candidates = @($target)
foreach ($a in $alive) { if ($candidates -notcontains $a.IP) { $candidates += $a.IP } }
if ($neigh) { foreach ($n in $neigh) { if ($candidates -notcontains $n.IPAddress) { $candidates += $n.IPAddress } } }

W "Port probe:"
foreach ($ip in $candidates) {
    $open = @()
    foreach ($pt in $ports) { if (Test-Port $ip $pt) { $open += $pt } }
    if ($open.Count -gt 0) {
        W ("  {0}  open: {1}" -f $ip, ($open -join ', '))
    } else {
        W ("  {0}  no open port" -f $ip)
    }
    foreach ($pt in $open) {
        if ($pt -eq 80 -or $pt -eq 8080 -or $pt -eq 8000) {
            try {
                $uri = 'http://' + $ip + ':' + $pt + '/'
                $r = Invoke-WebRequest -Uri $uri -TimeoutSec 3 -UseBasicParsing -ErrorAction Stop
                W ("    HTTP {0}: status {1}  Server={2}" -f $pt, $r.StatusCode, $r.Headers['Server'])
                if ($r.Content -match '<title>(.*?)</title>') { W ("    title: " + $Matches[1].Trim()) }
            } catch {
                $msg = $_.Exception.Message
                W ("    HTTP {0}: {1}" -f $pt, $msg)
            }
        }
    }
}

# ---- 5. cleanup: WiFi back to primary, /32 route only for the camera ----
W "Cleanup: WiFi regains priority, keep a /32 route for $target"
Set-NetIPInterface -InterfaceIndex $ifIndex -InterfaceMetric 9000 -ErrorAction SilentlyContinue
Remove-NetRoute -InterfaceIndex $ifIndex -DestinationPrefix "$target/32" -Confirm:$false -ErrorAction SilentlyContinue
New-NetRoute -InterfaceIndex $ifIndex -DestinationPrefix "$target/32" -ErrorAction SilentlyContinue | Out-Null

W "Final 192.168.1.x routes:"
Get-NetRoute -AddressFamily IPv4 | Where-Object { $_.DestinationPrefix -like '192.168.1.*' } |
    Select-Object DestinationPrefix, InterfaceAlias, NextHop, RouteMetric |
    Format-Table -AutoSize | Out-String | ForEach-Object { W $_ }

W "Done."
