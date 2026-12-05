@echo off
setlocal
title RDK X5 Wi-Fi Console
set "RDK_SSH=%SystemRoot%\System32\OpenSSH\ssh.exe"
if not exist "%RDK_SSH%" (
  echo Windows OpenSSH client was not found.
  pause
  exit /b 1
)
if /I "%~1"=="--check" (
  "%RDK_SSH%" -V
  echo RDK Wi-Fi launcher check OK.
  exit /b 0
)
echo RDK Wi-Fi: sunrise@192.168.0.139
echo Console: http://127.0.0.1:18765/
echo Enter the SSH password and keep this window open.
echo Close the control page before ending this SSH tunnel.
"%RDK_SSH%" -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -o StrictHostKeyChecking=yes -L 127.0.0.1:18765:127.0.0.1:18765 sunrise@192.168.0.139 "echo SSH tunnel ready. Open http://127.0.0.1:18765/ in your PC browser.; exec sleep infinity"
echo SSH tunnel ended.
pause
endlocal
