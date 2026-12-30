@echo off
setlocal
cd /d "%~dp0"
where py >nul 2>nul && (set "PY=py -3") || (set "PY=python")
%PY% --version >nul 2>nul || (echo Instala Python 3 desde python.org y marca "Add Python to PATH". & pause & exit /b 1)

if not exist herramientas.zip (
  if not exist "..\GarruchoControl.exe" (echo Falta GarruchoControl.exe en la carpeta de arriba. & pause & exit /b 1)
  echo Sacando las herramientas de Arduino del .exe...
  start "" /wait "..\GarruchoControl.exe" --extraer-herramientas "%cd%"
)
if not exist herramientas.zip (echo No se han podido sacar las herramientas de Arduino. & pause & exit /b 1)

%PY% -m pip install --disable-pip-version-check pyinstaller pyserial || goto error
%PY% -m PyInstaller --noconfirm --clean --onefile --windowed --noupx --name GarruchoControl --distpath nuevo --workpath build --specpath build --add-data "%cd%\firmware;firmware" --add-data "%cd%\profiles;profiles" --add-data "%cd%\herramientas.zip;." --hidden-import serial.tools.list_ports GarruchoControl.py || goto error
echo.
echo Listo: codigo\nuevo\GarruchoControl.exe
pause
exit /b 0

:error
echo.
echo No se ha podido compilar. Revisa los mensajes de arriba.
pause
exit /b 1