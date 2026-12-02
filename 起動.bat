@echo off
rem Rail Ride Analyzer - open on this PC
rem  - Starts a small local server (python) minimized and opens the app in its own Edge window.
rem  - Records opened on the PC are kept in Edge for http://localhost:8792 .
rem  - Measuring needs a phone (GPS / motion sensors). On the PC, load the JSON exported from the phone.
rem  - To stop the server, close the minimized "RailRideAnalyzer-server" window.
setlocal
cd /d "%~dp0"
set PORT=8792
set URL=http://localhost:%PORT%/

python --version >nul 2>&1
if errorlevel 1 (
  echo Python was not found. Opening the online version instead.
  start "" "https://salt6004.github.io/rail-ride-analyzer/"
  exit /b
)

rem Start the server only if nothing is listening on the port yet
netstat -ano | findstr /r /c:"127.0.0.1:%PORT% .*LISTENING" >nul
if errorlevel 1 (
  start "RailRideAnalyzer-server" /min python -m http.server %PORT% --bind 127.0.0.1
)

rem Wait until the server is listening (up to about 15 s)
for /l %%i in (1,1,15) do (
  netstat -ano | findstr /r /c:"127.0.0.1:%PORT% .*LISTENING" >nul && goto open
  ping -n 2 127.0.0.1 >nul
)

:open
rem Open in an app-style Edge window
start "" msedge --app=%URL%
exit /b
