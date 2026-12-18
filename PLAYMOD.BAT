@echo off
rem Play a MOD (or WAV) file with MODPLAY. Uses the BLASTER setting if there
rem is one (DOSBox-X sets it), otherwise a Sound Blaster Pro 2 at 220h/IRQ 7/DMA 1.
rem Usage: PLAYMOD [file] [MODPLAY options, e.g. /R:16000 /M /L /F /Q]

rem (FOR instead of IF "%BLASTER%"=="": BLASTER contains spaces, which
rem COMMAND.COM can't compare)
for %%a in (%BLASTER%) do goto haveSB
set BLASTER=A220 I7 D1 T4
:haveSB

if "%1"=="" goto default
C:\BUILD\MODPLAY.EXE %1 %2 %3 %4 %5 %6 %7 %8 %9
goto end

:default
C:\BUILD\MODPLAY.EXE C:\TEST\CRYSTAL.MOD

:end
