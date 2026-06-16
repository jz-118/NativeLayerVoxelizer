@echo off
setlocal
cd /d "%~dp0\.."
cmake -S . -B build_vs2022_no_cgal -G "Visual Studio 17 2022" -A x64 -DVOXELIZER_USE_CGAL=OFF
if errorlevel 1 exit /b 1
cmake --build build_vs2022_no_cgal --config Release
if errorlevel 1 exit /b 1
if not exist "..\native" mkdir "..\native"
copy /Y "build_vs2022_no_cgal\bin\Release\voxelizer_cli.exe" "..\native\voxelizer_cli.exe"
if errorlevel 1 exit /b 1

echo.
echo Built no-CGAL fallback and copied:
echo   %cd%\build_vs2022_no_cgal\bin\Release\voxelizer_cli.exe
echo   %cd%\..\native\voxelizer_cli.exe
endlocal
