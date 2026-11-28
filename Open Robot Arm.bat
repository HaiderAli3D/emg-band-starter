@echo off
rem Drives the SO-ARM101 with the EMG band. Uses the LeRobot Python from the SO-ARM101 project.
rem Close the sensor windows and the game first: only one program can use the band.
cd /d "%~dp0"
set "ARMPY=C:\Projects\RobSoc\SO-ARM101\.venv\Scripts\python.exe"
"%ARMPY%" tools\arm.py %*
if errorlevel 1 pause
