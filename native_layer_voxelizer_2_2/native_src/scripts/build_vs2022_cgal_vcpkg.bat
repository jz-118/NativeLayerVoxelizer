@echo off
setlocal
cd /d "%~dp0\.."

if "%VCPKG_ROOT%"=="" (
  echo ERROR: Please set VCPKG_ROOT to your vcpkg directory.
  echo Example: setx VCPKG_ROOT C:\dev\vcpkg
  exit /b 1
)

if not exist "%VCPKG_ROOT%\scripts\buildsystems\vcpkg.cmake" (
  echo ERROR: Cannot find %VCPKG_ROOT%\scripts\buildsystems\vcpkg.cmake
  exit /b 1
)

cmake -S . -B build_vs2022_cgal -G "Visual Studio 17 2022" -A x64 ^
  -DCMAKE_TOOLCHAIN_FILE="%VCPKG_ROOT%\scripts\buildsystems\vcpkg.cmake" ^
  -DVCPKG_TARGET_TRIPLET=x64-windows-release ^
  -DVOXELIZER_USE_CGAL=ON
if errorlevel 1 exit /b 1

cmake --build build_vs2022_cgal --config Release
if errorlevel 1 exit /b 1

if not exist "..\native" mkdir "..\native"
copy /Y "build_vs2022_cgal\bin\Release\voxelizer_cli.exe" "..\native\voxelizer_cli.exe"
if errorlevel 1 exit /b 1

echo.
echo Built and copied:
echo   %cd%\build_vs2022_cgal\bin\Release\voxelizer_cli.exe
echo   %cd%\..\native\voxelizer_cli.exe
endlocal
