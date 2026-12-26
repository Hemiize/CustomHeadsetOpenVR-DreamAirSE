@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers nudge_test.cpp /Fobin\ /Fe:bin\nudge_test.exe || exit /b 1
bin\nudge_test.exe
