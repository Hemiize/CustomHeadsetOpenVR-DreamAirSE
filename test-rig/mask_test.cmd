@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers mask_test.cpp ..\CustomHeadsetOpenVR\src\HiddenArea\HiddenArea.cpp /Fobin\ /Fe:bin\mask_test.exe || exit /b 1
bin\mask_test.exe
