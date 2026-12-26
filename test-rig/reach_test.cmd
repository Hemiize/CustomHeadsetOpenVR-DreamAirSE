@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers reach_test.cpp /Fobin\ /Fe:bin\reach_test.exe || exit /b 1
bin\reach_test.exe
