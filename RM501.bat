@echo off
rem Double-click to open the RM-501 panel. It always starts in simulation.
title RM501
cd /d "%~dp0"
set "PY="
call :find
if defined PY goto run
echo Python is not installed yet. Starting the installer...
0_install.exe
call :find
if defined PY goto run
echo.
echo Python was not found. Run 0_install.exe again, then double-click RM501.bat.
pause
exit /b 1

:run
%PY% tools\start.py
if errorlevel 1 pause
exit /b

:find
call :try python
call :try py -3
for %%v in (312 313 311 310 39 38) do if exist "%LOCALAPPDATA%\Programs\Python\Python%%v\python.exe" call :try "%LOCALAPPDATA%\Programs\Python\Python%%v\python.exe"
exit /b

:try
if defined PY exit /b
%* -c "import sys,tkinter;sys.exit(sys.maxsize<2**32 or sys.version_info<(3,8))" >nul 2>nul
if not errorlevel 1 set PY=%*
exit /b
