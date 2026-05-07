@echo off
chcp 65001 >nul
setlocal

set GUROBI_HOME=D:\Application_install\gurobi\win64
set GUROBI_JAR=%GUROBI_HOME%\lib\gurobi.jar
set SRC_DIR=src\main\java
set OUT_DIR=out

if not exist "%OUT_DIR%" mkdir "%OUT_DIR%"

echo [1] Compiling 2E-VRP-D BCP Java implementation...
if exist sources.tmp del sources.tmp
for /R "%SRC_DIR%" %%f in (*.java) do (
  echo %%f>> sources.tmp
)
javac -encoding UTF-8 -cp "%GUROBI_JAR%" -d "%OUT_DIR%" @sources.tmp
set JAVAC_ERROR=%ERRORLEVEL%
del sources.tmp
if %JAVAC_ERROR% neq 0 (
  echo [ERROR] Compilation failed.
  exit /b %JAVAC_ERROR%
)
echo [OK] Compilation successful.
endlocal
