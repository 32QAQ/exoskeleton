param([string]$RdkHost = '192.168.137.10', [ValidateSet(18765,18767)][int]$ConsolePort = 18767)
$ErrorActionPreference = 'Stop'
$sshPath = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
Write-Host ('RDK motor console: http://127.0.0.1:' + $ConsolePort + '/')
Write-Host ('RDK SSH: sunrise@' + $RdkHost)
Write-Host 'Enter the sunrise SSH password. Keep this window open while using the console.'
Write-Host 'Close the control page before ending this SSH tunnel.'
& $sshPath -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -o StrictHostKeyChecking=yes -L ('127.0.0.1:' + $ConsolePort + ':127.0.0.1:18765') ('sunrise@' + $RdkHost) "echo 'SSH tunnel ready. Use the local console URL printed above.'; exec sleep infinity"
