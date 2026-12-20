@echo off
title Doppler847 - EXE bouwen
cd /d "%~dp0"
echo.
echo  Doppler847.exe wordt gebouwd. Dit duurt een paar minuten.
echo.

where py >nul 2>nul
if %errorlevel%==0 (set PY=py) else (set PY=python)
%PY% --version >nul 2>nul
if not %errorlevel%==0 (
  echo  Python is niet gevonden.
  echo  Installeer Python 3.12 van python.org en vink "Add python.exe to PATH" aan.
  pause
  exit /b 1
)

%PY% -m pip install --upgrade pip
%PY% -m pip install pyinstaller pyserial skyfield skyfield-data numpy sounddevice
if not %errorlevel%==0 (
  echo  Installeren van de onderdelen is mislukt.
  pause
  exit /b 1
)

%PY% -m PyInstaller --noconfirm --clean --onefile --windowed ^
  --name Doppler847 --icon doppler847.ico ^
  --add-data "doppler847.ico;." ^
  --collect-data skyfield --collect-data skyfield_data --hidden-import sounddevice --collect-all _sounddevice_data ^
  doppler847.py
if not %errorlevel%==0 (
  echo  Bouwen is mislukt.
  pause
  exit /b 1
)

copy /y dist\Doppler847.exe . >nul
echo.
echo  Klaar: Doppler847.exe staat in deze map.
echo.
pause
