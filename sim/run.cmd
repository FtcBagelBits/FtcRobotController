@echo off
setlocal
cd /d "%~dp0"
if not defined JAVA_HOME if exist "%ProgramFiles%\Android\Android Studio\jbr\bin\javac.exe" set "JAVA_HOME=%ProgramFiles%\Android\Android Studio\jbr"
if defined JAVA_HOME set "PATH=%JAVA_HOME%\bin;%PATH%"
where javac >nul 2>nul || (echo Install JDK 17 or newer or set JAVA_HOME. & exit /b 1)
if not exist build mkdir build
set "out=build\classes-%RANDOM%-%RANDOM%"
mkdir "%out%" || exit /b 1
javac --release 17 -encoding UTF-8 -d "%out%" -sourcepath "..\TeamCode\src\main\java;src" src\bob\*.java || exit /b 1
mkdir "%out%\web" || exit /b 1
for %%F in (web\*.js web\*.css web\index.html) do copy /y "%%F" "%out%\web\" >nul || exit /b 1
jar --create --file "build\bob.jar" --main-class bob.Main -C "%out%" bob -C "%out%" org -C "%out%" web -C .. LICENSE || exit /b 1
rmdir /s /q "%out%"
if /i "%~1"=="build" exit /b 0
java -Xmx384m -jar "build\bob.jar" %*
exit /b %errorlevel%
