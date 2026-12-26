@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers replay.cpp /Fobin\ /Fe:bin\replay.exe || exit /b 1
bin\replay.exe
