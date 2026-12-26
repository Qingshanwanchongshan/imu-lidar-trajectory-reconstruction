param(
    [string]$OutputDirectory = (Join-Path $PSScriptRoot '..\data\diagnostics')
)

# Read-only device inventory. Does not open serial ports, configure adapters,
# change the firewall, send sensor commands, or alter device parameters.
$ErrorActionPreference = 'Stop'
$report = [ordered]@{
    captured_at = (Get-Date).ToString('o')
    computer_name = $env:COMPUTERNAME
    purpose = 'Hardware detection only; this report does not prove data streaming or synchronization.'
    serial_ports = @()
    physical_adapters = @()
    ipv4_addresses = @()
    usb_devices = @()
    sensor_processes = @()
    errors = @()
}

try {
    $report.serial_ports = @(Get-CimInstance Win32_SerialPort |
        Select-Object DeviceID, Name, PNPDeviceID)
} catch { $report.errors += "Serial inventory: $($_.Exception.Message)" }
try {
    $report.physical_adapters = @(Get-NetAdapter -Physical |
        Select-Object Name, InterfaceDescription, Status, LinkSpeed, ifIndex)
} catch { $report.errors += "Adapter inventory: $($_.Exception.Message)" }
try {
    $report.ipv4_addresses = @(Get-NetIPAddress -AddressFamily IPv4 |
        Select-Object InterfaceAlias, IPAddress, PrefixLength, AddressState)
} catch { $report.errors += "IPv4 inventory: $($_.Exception.Message)" }
try {
    $report.usb_devices = @(Get-PnpDevice -PresentOnly |
        Where-Object { $_.InstanceId -match '^USB\\VID_' } |
        Select-Object Status, Class, FriendlyName, InstanceId)
} catch { $report.errors += "USB inventory: $($_.Exception.Message)" }
try {
    $report.sensor_processes = @(Get-Process |
        Where-Object { $_.ProcessName -match 'Toffuture|IMU|H30|H-30' } |
        Select-Object ProcessName, Id, MainWindowTitle)
} catch { $report.errors += "Process inventory: $($_.Exception.Message)" }

$destination = [System.IO.Path]::GetFullPath($OutputDirectory)
[System.IO.Directory]::CreateDirectory($destination) | Out-Null
$filename = 'environment_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '_' +
    [guid]::NewGuid().ToString('N').Substring(0, 8) + '.json'
$path = Join-Path $destination $filename
$json = $report | ConvertTo-Json -Depth 7
$encoding = New-Object System.Text.UTF8Encoding($false)
[System.IO.File]::WriteAllText($path, $json, $encoding)
Write-Output "Saved device inventory: $path"
Write-Output 'Physical adapters:'
$report.physical_adapters | Format-Table Name, Status, LinkSpeed -AutoSize
Write-Output 'Serial ports (Bluetooth ports do not establish an IMU connection):'
$report.serial_ports | Format-Table DeviceID, Name -AutoSize
if ($report.errors.Count -gt 0) {
    Write-Warning ($report.errors -join [Environment]::NewLine)
}
