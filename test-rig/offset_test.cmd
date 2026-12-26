@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers offset_test.cpp /Fobin\ /Fe:bin\offset_test.exe || exit /b 1
bin\offset_test.exe
