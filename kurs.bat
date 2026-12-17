@echo off
setlocal
cd /d "%~dp0"

if /i "%~1"=="build" goto build
if /i "%~1"=="test" goto test
if /i "%~1"=="check" goto check
if /i "%~1"=="run" goto run
if /i "%~1"=="experiments" goto experiments
if /i "%~1"=="demo" goto demo
if /i "%~1"=="obstacle" goto obstacle
if /i "%~1"=="view" goto view
if /i "%~1"=="stop" goto stop
if /i "%~1"=="shell" goto shell
goto help

:build
docker compose build
goto end

:test
docker compose run --rm --no-deps sim bash scripts/test.sh
goto end

:check
docker compose run --rm sim bash scripts/check_system.sh
goto end

:run
if "%~2"=="" (echo Usage: kurs run ^<scenario^> & goto end)
docker compose run --rm sim bash scripts/run_scenario.sh %2
goto end

:experiments
for %%S in (T2 T3 T4 T5_m040 T5_m050 T5_m060) do (
  echo ===== %%S
  docker compose run --rm sim bash scripts/run_scenario.sh %%S
)
goto end

:demo
set SCEN=%~2
if "%SCEN%"=="" set SCEN=demo
docker compose run --rm --service-ports -d --name fpv-kursova-demo sim bash scripts/demo.sh %SCEN%
echo Gazebo: http://localhost:6090/vnc.html
echo Logs:   docker logs -f fpv-kursova-demo
goto end

:obstacle
if "%~3"=="" (echo Usage: kurs obstacle ^<x^> ^<y^> [size] & goto end)
docker exec fpv-kursova-demo bash scripts/spawn_obstacle.sh %2 %3 %4
goto end

:view
docker exec fpv-kursova-demo bash scripts/gui_view.sh %2 %3
goto end

:stop
docker rm -f fpv-kursova-demo
goto end

:shell
docker compose run --rm sim bash
goto end

:help
echo Usage: kurs ^<command^>
echo   build                 build the Docker image
echo   test                  run unit tests with coverage
echo   check                 T1: start simulation and check topics, services and TF
echo   run ^<scenario^>        run one scenario headless (T2, T3, T4, T5_m040, T5_m050, T5_m060)
echo   experiments           run T2..T5 one after another
echo   demo [scenario]       run a mission with Gazebo view on http://localhost:6090/vnc.html
echo   obstacle ^<x^> ^<y^> [s]  add a box obstacle to the running demo
echo   view top^|side^|follow  move the Gazebo camera in the running demo
echo   stop                  stop the demo container
echo   shell                 bash inside a new container

:end
endlocal
