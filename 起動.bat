@echo off
rem Preview on PC (GPS and motion sensors work only on a phone)
cd /d "%~dp0"
start "" http://localhost:8792/
python -m http.server 8792
