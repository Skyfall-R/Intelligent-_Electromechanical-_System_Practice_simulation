@echo off
set "WEBOTS_EXE=D:\Webots\msys64\mingw64\bin\webots.exe"
if not exist "%WEBOTS_EXE%" (
  echo [ERROR] Cannot find Webots at %WEBOTS_EXE%
  pause
  exit /b 1
)
"%WEBOTS_EXE%" "%~dp0worlds\collection_route_study.wbt"
