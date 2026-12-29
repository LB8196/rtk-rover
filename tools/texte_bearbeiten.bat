@echo off
rem Startet den Simulator mit Textbearbeitung (Doppelklick genuegt).
rem Geaenderte Texte landen direkt in web\index.html.
cd /d "%~dp0"
start "" "http://localhost:8080/?bearbeiten"
"%USERPROFILE%\.platformio\penv\Scripts\python.exe" -I web_sim.py
pause
