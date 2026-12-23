@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0windows_shortcuts.ps1" open_cad %*
if errorlevel 1 pause
