@echo off
setlocal

set "ROOT=%~dp0..\.."
for %%I in ("%ROOT%") do set "ROOT=%%~fI"
set "SOLUTION=%ROOT%\Kinematics6DoF.sln"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"

if not exist "%SOLUTION%" (
	echo Solution not found: "%SOLUTION%"
	exit /b 2
)

if not exist "%VSWHERE%" (
	echo Visual Studio Installer vswhere.exe not found: "%VSWHERE%"
	exit /b 2
)

set "DEVENV="
for /f "usebackq delims=" %%I in (`"%VSWHERE%" -latest -products * -find Common7\IDE\devenv.exe`) do set "DEVENV=%%I"

if not defined DEVENV (
	echo Visual Studio IDE was not found.
	exit /b 2
)

echo Opening Kinematics6DoF.sln and starting Test Explorer's Run All Tests command...
"%DEVENV%" "%SOLUTION%" /Command "Test.RunAllTests"
set "VS_EXIT=%ERRORLEVEL%"

if not "%VS_EXIT%"=="0" (
	echo Visual Studio exited with code %VS_EXIT%.
	exit /b %VS_EXIT%
)

echo Visual Studio has closed. Confirm the test results in Test Explorer.
echo This exit code reports Visual Studio launch/exit status, not test pass/fail.
exit /b 0