@echo off
setlocal enabledelayedexpansion

:: Set the source directory to the current directory
set SOURCE_DIR=.

:: Set the output files
set HEADER_FILE=header_files.cmake
set SOURCE_FILE=source_files.cmake

:: Initialize the output files
echo # Auto-generated header files list > %HEADER_FILE%
echo set(HEADER_FILES > %HEADER_FILE%

echo # Auto-generated source files list > %SOURCE_FILE%
echo set(SOURCE_FILES > %SOURCE_FILE%

:: Iterate over all .h files
for %%f in (*.h) do (
    echo    %%f >> %HEADER_FILE%
)

:: Iterate over all .cpp files
for %%f in (*.cpp) do (
    echo    %%f >> %SOURCE_FILE%
)

:: End the file lists
echo ) >> %HEADER_FILE%
echo ) >> %SOURCE_FILE%

echo Header files list generated in %HEADER_FILE%
echo Source files list generated in %SOURCE_FILE%