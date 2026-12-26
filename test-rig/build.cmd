@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc /LD /I..\ThirdParty\pvr mock.cpp /Fobin\ /Fe:bin\mockPVRClient6.dll || exit /b 1
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers client.cpp /Fobin\ /Fe:bin\client.exe ..\ThirdParty\openvr\lib\win64\openvr_api.lib || exit /b 1
cl /nologo /std:c++17 /O2 /EHsc /I..\ThirdParty\openvr\headers real.cpp /Fobin\ /Fe:bin\real.exe ..\ThirdParty\openvr\lib\win64\openvr_api.lib || exit /b 1
copy /y ..\ThirdParty\openvr\bin\win64\openvr_api.dll bin\ >nul
