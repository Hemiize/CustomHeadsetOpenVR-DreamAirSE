@echo off
rem record.cmd <new file> <seconds>. Only reads from Pimax's service, SteamVR may be running.
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\pvr record.cpp /Fobin\ /Fe:bin\record.exe || exit /b 1
bin\record.exe %1 %2
