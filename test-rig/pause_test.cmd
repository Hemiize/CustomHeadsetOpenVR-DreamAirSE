@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers pause_test.cpp /Fobin\ /Fe:bin\pause_test.exe || exit /b 1
bin\pause_test.exe
