@echo off
rem Opens the sensor windows: gesture recognition (pinch.py) and the live line graphs.
rem Keys in the windows: g = gesture calibration, s = shake calibration, c = clench.
rem Close the game and plot.py first: only one program can use the board at a time.
cd /d "%~dp0"
python tools\pinch.py %*
if errorlevel 1 pause
