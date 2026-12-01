<#
  network_test.ps1 - verify the ESP32 Access Point from a connected Windows laptop.
  Run AFTER joining "My_Custom_Network":
    powershell -ExecutionPolicy Bypass -File .\ESP_AP_WebServer\tools\network_test.ps1
  Results are saved to ESP_AP_WebServer\test_results.txt
#>
$AP_IP   = "192.168.4.1"
$AP_SSID = "My_Custom_Network"
$Out     = Join-Path (Split-Path $PSScriptRoot -Parent) "test_results.txt"
$pass = 0; $fail = 0

"ESP32 AP network test - $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')" | Out-File $Out -Encoding utf8
function Log($t)       { Write-Host $t; $t | Out-File $Out -Append -Encoding utf8 }
function Section($t)   { Log ""; Log "==== $t ====" }
function Result($ok, $msg) {
  if ($ok) { $script:pass++; Write-Host "[PASS] $msg" -ForegroundColor Green; "[PASS] $msg" | Out-File $Out -Append -Encoding utf8 }
  else     { $script:fail++; Write-Host "[FAIL] $msg" -ForegroundColor Red;   "[FAIL] $msg" | Out-File $Out -Append -Encoding utf8 }
}

# ---- 1. Layer 1/2: associated with the right SSID? ----
Section "1. Wi-Fi association (Layer 1/2)"
$wl = netsh wlan show interfaces | Out-String
Log $wl.Trim()
$ssid = if ($wl -match '(?m)^\s*SSID\s*:\s*(.+)$') { $Matches[1].Trim() } else { "" }
Result ($ssid -eq $AP_SSID) "Connected SSID is '$ssid' (expected $AP_SSID)"
Result ($wl -match 'WPA2-Personal') "Authentication is WPA2-Personal"
Result ($wl -match '(?m)Channel\s*:\s*1\s*$') "Radio channel is 1"

# ---- 2. Layer 3: DHCP lease from the ESP32 ----
Section "2. IP configuration via DHCP (Layer 3)"
$cfg = Get-NetIPConfiguration | Where-Object { $_.IPv4DefaultGateway.NextHop -eq $AP_IP -or ($_.IPv4Address.IPAddress -like '192.168.4.*') } | Select-Object -First 1
if ($cfg) {
  $ip = $cfg.IPv4Address.IPAddress; $gw = $cfg.IPv4DefaultGateway.NextHop
  $prefix = $cfg.IPv4Address.PrefixLength; $dns = ($cfg.DNSServer | Where-Object AddressFamily -eq 2).ServerAddresses -join ', '
  Log "Interface : $($cfg.InterfaceAlias)"; Log "Client IP : $ip/$prefix"; Log "Gateway   : $gw"; Log "DNS       : $dns"
  Result ($ip -like '192.168.4.*') "Client got DHCP address $ip in 192.168.4.0/24"
  Result ($prefix -eq 24) "Subnet mask is /24 (255.255.255.0)"
  Result ($gw -eq $AP_IP) "Default gateway is $AP_IP"
} else { Result $false "No interface with a 192.168.4.x address - DHCP failed or not connected" }

# ---- 3. ARP: resolve the AP's MAC ----
Section "3. ARP resolution (Layer 2 <-> 3)"
ping -n 1 $AP_IP | Out-Null
$arp = arp -a | Select-String $AP_IP | Select-Object -First 1
Log "$arp"
# Known hub AP MACs: ESP32 DevKit and NodeMCU ESP-12E
$hubs = @{ '7c-9e-bd-e4-15-6d' = 'ESP32 DevKit'; 'e2-98-06-ad-7a-11' = 'NodeMCU ESP8266' }
$hit = $hubs.Keys | Where-Object { "$arp" -match $_ } | Select-Object -First 1
Result ([bool]$hit) "192.168.4.1 resolves to hub AP MAC $hit ($($hubs[$hit]))"

# ---- 4. ICMP ping ----
Section "4. ICMP ping (20 echo requests)"
$p = ping -n 20 $AP_IP | Out-String
Log $p.Trim()
$loss = if ($p -match '\((\d+)% loss\)') { [int]$Matches[1] } else { 100 }
Result ($loss -eq 0) "Packet loss $loss%"
if ($p -match 'Average = (\d+)ms') { Result ([int]$Matches[1] -lt 100) "Average RTT $($Matches[1]) ms (< 100 ms)" }

Section "4b. Ping with large payload (1400 bytes, don't fragment)"
$pl = ping -n 5 -l 1400 -f $AP_IP | Out-String
Log $pl.Trim()
Result ($pl -match 'Received = [1-5]') "Large 1400-byte packets get through (MTU OK)"

# ---- 5. Path: AP should be exactly 1 hop ----
Section "5. Traceroute (hop count)"
$tr = tracert -d -h 3 -w 1000 $AP_IP | Out-String
Log $tr.Trim()
Result ($tr -match '(?m)^\s*1\s+.*192\.168\.4\.1') "192.168.4.1 reached in 1 hop (directly connected)"

# ---- 6. Layer 4: TCP port 80 ----
Section "6. TCP port 80 (Layer 4)"
$tcp = Test-NetConnection $AP_IP -Port 80 -WarningAction SilentlyContinue
Log "TcpTestSucceeded : $($tcp.TcpTestSucceeded)"
Result $tcp.TcpTestSucceeded "TCP 3-way handshake to port 80 succeeds"

# ---- 7. Layer 7: HTTP ----
Section "7. HTTP application layer (Layer 7)"
try {
  $r = Invoke-WebRequest "http://$AP_IP/" -UseBasicParsing -TimeoutSec 5
  Log "GET /  -> $($r.StatusCode), $($r.RawContentLength) bytes, Content-Type: $($r.Headers['Content-Type'])"
  Result ($r.StatusCode -eq 200 -and $r.Content -match 'ESP Wi-Fi Access Point|ESP32 IoT Hub') "Dashboard page served (HTTP 200)"
} catch { Result $false "GET / failed: $($_.Exception.Message)" }

try {
  $s = Invoke-RestMethod "http://$AP_IP/api/status" -TimeoutSec 5
  Log "GET /api/status -> $($s | ConvertTo-Json -Compress -Depth 5)"
  $n = if ($s.net) { $s.net } else { $s }          # IoT hub nests network info under "net"
  Result ($n.ssid -eq $AP_SSID) "API reports SSID $($n.ssid)"
  Result ($n.ip -eq $AP_IP) "API reports IP $($n.ip)"
  Result ([int]$n.clients -ge 1) "API reports $($n.clients) connected client(s) (this laptop counts)"
  if ($s.stations) {
    $me = $s.stations | Where-Object { $_.ip -eq $ip }
    Result ([bool]$me) "Hub's device table lists this laptop ($ip, RSSI $($me.rssi) dBm)"
  }
} catch { Result $false "GET /api/status failed: $($_.Exception.Message)" }

# IoT hub only: node reporting + LED control round-trip
if ($s.net) {
  Section "7b. IoT hub API (node report + actuator)"
  try {
    Invoke-RestMethod "http://$AP_IP/api/node?id=laptop&key=test&value=42" -Method Post -TimeoutSec 5 | Out-Null
    $s2 = Invoke-RestMethod "http://$AP_IP/api/status" -TimeoutSec 5
    $node = $s2.nodes | Where-Object { $_.id -eq 'laptop' -and $_.key -eq 'test' }
    Result ($node.value -eq '42') "Node report stored by hub (laptop/test = $($node.value), from $($node.ip))"
    $before = $s2.led.onboard
    Invoke-RestMethod "http://$AP_IP/api/led?pin=onboard&state=toggle" -Method Post -TimeoutSec 5 | Out-Null
    $after = (Invoke-RestMethod "http://$AP_IP/api/status" -TimeoutSec 5).led.onboard
    Result ($after -ne $before) "Onboard LED toggled remotely ($before -> $after)"
    Invoke-RestMethod "http://$AP_IP/api/led?pin=onboard&state=toggle" -Method Post -TimeoutSec 5 | Out-Null
  } catch { Result $false "IoT API test failed: $($_.Exception.Message)" }
}

try { Invoke-WebRequest "http://$AP_IP/does-not-exist" -UseBasicParsing -TimeoutSec 5 | Out-Null; Result $false "Unknown path should return 404" }
catch { $code = [int]$_.Exception.Response.StatusCode; Log "GET /does-not-exist -> $code"; Result ($code -eq 404) "Unknown path returns HTTP 404" }

# ---- 8. HTTP response time ----
Section "8. HTTP latency (20 x /api/status)"
$times = @()
for ($i = 0; $i -lt 20; $i++) {
  $sw = [Diagnostics.Stopwatch]::StartNew()
  try { Invoke-WebRequest "http://$AP_IP/api/status" -UseBasicParsing -TimeoutSec 5 | Out-Null; $times += $sw.ElapsedMilliseconds } catch {}
}
if ($times.Count) {
  $st = $times | Measure-Object -Average -Minimum -Maximum
  Log ("ok {0}/20  min {1} ms  avg {2:N1} ms  max {3} ms" -f $times.Count, $st.Minimum, $st.Average, $st.Maximum)
  Result ($times.Count -eq 20) "All 20 HTTP requests answered"
} else { Result $false "No HTTP responses" }

# ---- 9. Isolation: the AP has no internet uplink ----
Section "9. No internet uplink (expected for a standalone AP)"
$inet = Test-NetConnection 8.8.8.8 -WarningAction SilentlyContinue -InformationLevel Quiet
Log "8.8.8.8 reachable: $inet"
Result (-not $inet) "Internet is NOT reachable - network is isolated as designed"

Section "SUMMARY"
Log "PASSED: $pass   FAILED: $fail"
Log "Saved to: $Out"
