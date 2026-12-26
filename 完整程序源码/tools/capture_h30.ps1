param(
    [ValidatePattern('^COM[0-9]+$')][string]$Port = 'COM5',
    [ValidateRange(1200, 3000000)][int]$BaudRate = 460800,
    [ValidateRange(1, 300)][double]$DurationSeconds = 10,
    [ValidateSet('unspecified', 'stationary_user_confirmed', 'moving_user_confirmed')]
    [string]$Condition = 'unspecified',
    [string]$OutputDirectory = ''
)

# Read-only serial payload capture. No Write, device reset, configuration
# command, receive-buffer discard, or change to stored sensor parameters.
$ErrorActionPreference = 'Stop'
$encoding = New-Object System.Text.UTF8Encoding($false)
if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
    $runName = (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '_h30_' +
        [guid]::NewGuid().ToString('N').Substring(0, 8)
    $OutputDirectory = Join-Path $PSScriptRoot (Join-Path '..\data' $runName)
}
$destination = [System.IO.Path]::GetFullPath($OutputDirectory)
if (Test-Path -LiteralPath $destination) {
    throw "Output directory already exists; use a new directory: $destination"
}
[System.IO.Directory]::CreateDirectory($destination) | Out-Null
$rawPath = Join-Path $destination 'imu_raw.bin'
$indexPath = Join-Path $destination 'receive_chunks.csv'
$metadataPath = Join-Path $destination 'capture.json'
$serial = New-Object System.IO.Ports.SerialPort($Port, $BaudRate,
    [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadTimeout = 100
$serial.ReadBufferSize = 262144
$raw = $null
$index = $null
$total = [long]0
$chunks = [long]0
$captureError = $null
$utcStart = [DateTimeOffset]::UtcNow.ToString('o')
$qpcStart = [System.Diagnostics.Stopwatch]::GetTimestamp()
$qpcEnd = $qpcStart
$qpcFrequency = [System.Diagnostics.Stopwatch]::Frequency
try {
    $raw = [System.IO.File]::Open($rawPath, [System.IO.FileMode]::CreateNew,
        [System.IO.FileAccess]::Write, [System.IO.FileShare]::Read)
    $index = New-Object System.IO.StreamWriter($indexPath, $false, $encoding)
    $index.WriteLine('chunk_index,raw_offset,byte_count,qpc_ticks,t_host_ns')
    $serial.Open()
    $qpcStart = [System.Diagnostics.Stopwatch]::GetTimestamp()
    $buffer = New-Object byte[] 65536
    $timer = [System.Diagnostics.Stopwatch]::StartNew()
    while ($timer.Elapsed.TotalSeconds -lt $DurationSeconds) {
        $available = $serial.BytesToRead
        if ($available -eq 0) {
            [System.Threading.Thread]::Sleep(1)
            continue
        }
        $count = $serial.Read($buffer, 0, [Math]::Min($available, $buffer.Length))
        $ticks = [System.Diagnostics.Stopwatch]::GetTimestamp()
        if ($count -gt 0) {
            # Decimal arithmetic avoids float truncation of a long-running QPC.
            $ns = [long][decimal]::Floor(([decimal]$ticks * 1000000000) / $qpcFrequency)
            $raw.Write($buffer, 0, $count)
            $index.WriteLine(('{0},{1},{2},{3},{4}' -f $chunks, $total, $count, $ticks, $ns))
            $total += $count
            $chunks += 1
        }
    }
} catch {
    $captureError = $_.Exception.Message
} finally {
    $qpcEnd = [System.Diagnostics.Stopwatch]::GetTimestamp()
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
    if ($index) { $index.Dispose() }
    if ($raw) { $raw.Dispose() }
}
$metadata = [ordered]@{
    schema_version = 1
    data_kind = 'real_measurement'
    port = $Port
    baud_rate = $BaudRate
    serial_mode = '8N1, no flow control, DTR false, RTS false'
    serial_payload_bytes_sent = 0
    sensor_configuration_changed = $false
    capture_started_utc = $utcStart
    capture_ended_utc = [DateTimeOffset]::UtcNow.ToString('o')
    requested_duration_s = $DurationSeconds
    qpc_start = $qpcStart
    qpc_end = $qpcEnd
    qpc_frequency_hz = $qpcFrequency
    qpc_high_resolution = [System.Diagnostics.Stopwatch]::IsHighResolution
    measured_capture_duration_s = ($qpcEnd - $qpcStart) / [double]$qpcFrequency
    timestamp_reference = 'After each serial Read returns, before disk writes'
    host_clock_api = 'System.Diagnostics.Stopwatch.GetTimestamp (Windows QPC)'
    machine_name = [System.Environment]::MachineName
    operator_reported_condition = $Condition
    chunk_timestamps_are_sensor_sample_times = $false
    raw_path = $rawPath
    receive_chunk_index_path = $indexPath
    bytes_received = $total
    read_chunks = $chunks
    error = $captureError
    capture_status = $(if ($captureError) { 'failed_or_partial' } elseif ($total -eq 0) { 'no_data' } else { 'raw_bytes_received' })
}
if (Test-Path -LiteralPath $rawPath) {
    $metadata.raw_sha256 = (Get-FileHash -LiteralPath $rawPath -Algorithm SHA256).Hash.ToLowerInvariant()
}
[System.IO.File]::WriteAllText($metadataPath, ($metadata | ConvertTo-Json -Depth 4), $encoding)
Write-Output ($metadata | ConvertTo-Json -Depth 4)
if ($captureError) { exit 2 }
if ($total -eq 0) { exit 1 }
