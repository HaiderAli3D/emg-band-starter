@echo off
cd /d "%~dp0"
python tools\game.py %*
if errorlevel 1 pause
