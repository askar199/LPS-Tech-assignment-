@echo off
setlocal

set "ROOT_DIR=%~dp0"
set "BUILD_TESTING=OFF"
set "BUILD_DIR=%ROOT_DIR%build\library"

if "%~1"=="--with-tests" (
    set "BUILD_TESTING=ON"
    set "BUILD_DIR=%ROOT_DIR%build\tests"
)

cmake -S "%ROOT_DIR%." -B "%BUILD_DIR%" ^
    -DBUILD_TESTING=%BUILD_TESTING% ^
    -DCMAKE_BUILD_TYPE=Release

if errorlevel 1 exit /b 1

cmake --build "%BUILD_DIR%" --config Release

exit /b %errorlevel%