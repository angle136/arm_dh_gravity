@echo off
setlocal
set "SCRIPT_DIR=%~dp0"
set "MATLAB_EXE="
for /f "delims=" %%M in ('where matlab 2^>nul') do if not defined MATLAB_EXE set "MATLAB_EXE=%%M"
if not defined MATLAB_EXE if exist "D:\Matlab_itself\bin\matlab.exe" set "MATLAB_EXE=D:\Matlab_itself\bin\matlab.exe"
if not defined MATLAB_EXE (
    echo MATLAB was not found on PATH or at D:\Matlab_itself\bin\matlab.exe.
    pause
    exit /b 1
)

"%MATLAB_EXE%" -nosplash -sd "%SCRIPT_DIR%" -r "try, new_arm_interactive('Offline'); catch ME, disp(getReport(ME,'extended')); pause; end"
