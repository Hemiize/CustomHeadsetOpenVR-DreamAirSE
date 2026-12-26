@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers blind_test.cpp /Fobin\ /Fe:bin\blind_test.exe || exit /b 1
bin\blind_test.exe
