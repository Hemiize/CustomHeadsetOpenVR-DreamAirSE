@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers /D_CRT_SECURE_NO_WARNINGS filter_input.cpp /Fobin\ /Fe:bin\filter_input.exe || exit /b 1
bin\filter_input.exe %1 %2
