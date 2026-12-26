@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers smoother_test.cpp /Fobin\ /Fe:bin\smoother_test.exe || exit /b 1
bin\smoother_test.exe
