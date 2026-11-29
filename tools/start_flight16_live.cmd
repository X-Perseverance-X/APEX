@echo off
rem Stair training (16 cm flight, ascent) with the live MuJoCo viewer. Simulation only.
cd /d "%~dp0.."
set PY=.runtime\sim-rl-env\Scripts\python.exe
if exist robot_learning\runs\flight16\sequence-up.json copy /y robot_learning\runs\flight16\sequence-up.json robot_learning\runs\flight16\sequence-up-onceki.json >nul
start "APEX merdiven egitimi" cmd /k "%PY% robot_learning\tools\flight16_train.py --variant up --workers 6 --validate 6 --com-range 0.02 0.04 --volts-range 7.4 8.2 --press 0.003"
timeout /t 8 /nobreak >nul
start "APEX merdiven canli izleme" cmd /k "%PY% robot_learning\tools\flight16_watch.py"
