@echo off
setlocal
cd /d "%~dp0\.."
call "%~dp0build_vs2022_cgal_vcpkg.bat"
if errorlevel 1 exit /b 1
cd /d "%~dp0\..\.."
if not exist _dist mkdir _dist
powershell -NoProfile -ExecutionPolicy Bypass -Command "if(Test-Path '_dist\NativeLayerVoxelizer_2_2_0_Addon.zip'){Remove-Item '_dist\NativeLayerVoxelizer_2_2_0_Addon.zip' -Force}; Compress-Archive -Path 'native_layer_voxelizer_2_2' -DestinationPath '_dist\NativeLayerVoxelizer_2_2_0_Addon.zip' -Force"
if errorlevel 1 exit /b 1
echo.
echo Blender installable zip:
echo   %cd%\_dist\NativeLayerVoxelizer_2_2_0_Addon.zip
endlocal
