@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers turn_test.cpp /Fobin\ /Fe:bin\turn_test.exe || exit /b 1
bin\turn_test.exe
