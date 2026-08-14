@echo off
cd /d "%~dp0"
python platform_cli.py batch --algorithm all --seeds 100 --targets 10 --capacity 4 --row-pitch 0.8
echo.
echo Results are in the results folder.
pause
