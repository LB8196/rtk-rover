@echo off
rem Startet den Simulator der Weboberflaeche (Doppelklick genuegt).
rem Weboberflaeche: http://localhost:8080   Steuerung: http://localhost:8080/sim
cd /d "%~dp0"
start "" http://localhost:8080
"%USERPROFILE%\.platformio\penv\Scripts\python.exe" -I web_sim.py
pause
