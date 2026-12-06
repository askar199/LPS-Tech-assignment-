@echo off
setlocal

set "ROOT_DIR=%~dp0"

call "%ROOT_DIR%build.bat" --with-tests

if errorlevel 1 exit /b 1

ctest --test-dir "%ROOT_DIR%build\tests" ^
    -C Release --output-on-failure

exit /b %errorlevel%