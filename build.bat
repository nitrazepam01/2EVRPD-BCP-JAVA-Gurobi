@echo off
chcp 65001 >nul
setlocal

set GUROBI_HOME=D:\Application_install\gurobi\win64
set GUROBI_JAR=%GUROBI_HOME%\lib\gurobi.jar
set SRC_DIR=src\main\java
set OUT_DIR=out
set TMP_OUT_DIR=out_build_tmp
set ARCHIVE_OUT_DIR=out_prev
set ARCHIVE_TMP_DIR=out_build_tmp_prev

if exist "%TMP_OUT_DIR%" (
  set ARCHIVE_TMP_DIR=%ARCHIVE_TMP_DIR%_%RANDOM%
  ren "%TMP_OUT_DIR%" "%ARCHIVE_TMP_DIR%"
)
mkdir "%TMP_OUT_DIR%"

echo [1] Compiling 2E-VRP-D BCP Java implementation...
if exist sources.tmp del sources.tmp
for /R "%SRC_DIR%" %%f in (*.java) do (
  echo %%f>> sources.tmp
)
javac -encoding UTF-8 -cp "%GUROBI_JAR%" -d "%TMP_OUT_DIR%" @sources.tmp
set JAVAC_ERROR=%ERRORLEVEL%
del sources.tmp
if %JAVAC_ERROR% neq 0 (
  echo [ERROR] Compilation failed.
  exit /b %JAVAC_ERROR%
)
if exist "%OUT_DIR%" (
  set ARCHIVE_OUT_DIR=out_prev_%RANDOM%
  ren "%OUT_DIR%" "%ARCHIVE_OUT_DIR%"
)
ren "%TMP_OUT_DIR%" "%OUT_DIR%"
echo [OK] Compilation successful.
endlocal
