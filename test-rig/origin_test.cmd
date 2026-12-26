@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers /I..\ThirdParty\pvr origin_test.cpp /Fobin\ /Fe:bin\origin_test.exe || exit /b 1
bin\origin_test.exe %1
