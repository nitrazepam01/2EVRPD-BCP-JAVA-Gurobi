@echo off
chcp 65001 >nul
setlocal

set GUROBI_HOME=D:\Application_install\gurobi\win64
set GUROBI_JAR=%GUROBI_HOME%\lib\gurobi.jar
set GUROBI_BIN=%GUROBI_HOME%\bin
set OUT_DIR=out

if "%~1"=="" (
  java -Djava.library.path="%GUROBI_BIN%" -cp "%OUT_DIR%;%GUROBI_JAR%" evrpd.Main "2E-VRP-D_instances\10_and_15_customers\Cardiff10_01.txt"
) else (
  java -Djava.library.path="%GUROBI_BIN%" -cp "%OUT_DIR%;%GUROBI_JAR%" evrpd.Main %*
)
endlocal
