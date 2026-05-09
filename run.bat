@echo off
chcp 65001 >nul
setlocal

if not defined GUROBI_HOME (
  echo [ERROR] GUROBI_HOME is not set.
  echo Set it to your Gurobi win64 directory, for example:
  echo   set GUROBI_HOME=C:\gurobi1300\win64
  exit /b 1
)
set GUROBI_JAR=%GUROBI_HOME%\lib\gurobi.jar
set GUROBI_BIN=%GUROBI_HOME%\bin
set OUT_DIR=out

if not exist "%GUROBI_JAR%" (
  echo [ERROR] Gurobi Java jar not found: "%GUROBI_JAR%"
  exit /b 1
)

if "%~1"=="" (
  java -Djava.library.path="%GUROBI_BIN%" -cp "%OUT_DIR%;%GUROBI_JAR%" evrpd.Main "2E-VRP-D_instances\10_and_15_customers\Cardiff10_01.txt"
) else (
  java -Djava.library.path="%GUROBI_BIN%" -cp "%OUT_DIR%;%GUROBI_JAR%" evrpd.Main %*
)
endlocal
