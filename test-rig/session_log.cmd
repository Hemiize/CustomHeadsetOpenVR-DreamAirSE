@echo off
rem session_log.cmd <folder for all sessions> [hours]. Start it before or while playing. It ends with SteamVR and then writes report.md.
setlocal
set "root=%~f1"
if "%~1"=="" set "root=%~dp0sessions"
set "hours=%~2"
if "%hours%"=="" set "hours=6"
call "%~dp0vc.cmd"
if not exist bin\session_log.exe cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\pvr /I..\ThirdParty\openvr\headers session_log.cpp /Fobin\ /Fe:bin\session_log.exe ..\ThirdParty\openvr\lib\win64\openvr_api.lib || exit /b 1
if not exist bin\openvr_api.dll copy /y ..\ThirdParty\openvr\bin\win64\openvr_api.dll bin\ >nul
for /f %%i in ('powershell -NoProfile -Command "Get-Date -Format yyyy-MM-dd_HH-mm-ss"') do set "folder=%root%\%%i"
if not exist "%root%" mkdir "%root%"
bin\session_log.exe "%folder%" %hours% || exit /b 1
python session_report.py "%folder%"
