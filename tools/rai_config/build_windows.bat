@echo off
REM Build RAI-Config.exe on Windows (needs Python 3.10+ from python.org, "Add to PATH" ticked)
cd /d "%~dp0"
py -3 -m pip install -r requirements.txt || goto :err
py -3 -m pytest -q ..\..\test\test_rai_protocol.py || goto :err
py -3 -m PyInstaller --noconfirm --clean --onefile --windowed --name RAI-Config --icon rai_icon.ico --add-data "rai_icon.ico;." --version-file version_info.txt rai_config.py || goto :err
echo.
echo Built: %~dp0dist\RAI-Config.exe
pause
exit /b 0
:err
echo BUILD FAILED
pause
exit /b 1
