@echo off
call "%~dp0vc.cmd"
cl /nologo /std:c++17 /O2 /EHsc filter_test.cpp /Fobin\ /Fe:bin\filter_test.exe || exit /b 1
bin\filter_test.exe
