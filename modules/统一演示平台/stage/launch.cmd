@echo off
setlocal
title CycleLab - Gazebo
set "arg="
if "%~1"=="--test" set "arg=--test"
wsl.exe -d Ubuntu-22.04 -- bash -lc "source ~/bicycle_ws/env.sh && exec python stage/launch.py %arg%"
if errorlevel 1 pause
