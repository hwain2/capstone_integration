@echo off
setlocal
cd /d "%~dp0"
set "file=S500_full_assembly.f3d"
if exist "%file%" goto verify
for %%i in (001 002 003) do if not exist "%file%.%%i" goto failed
copy /b "%file%.001"+"%file%.002"+"%file%.003" "%file%" >nul || goto failed
:verify
set "ps=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe"
if not exist "%ps%" set "ps=pwsh.exe"
"%ps%" -NoProfile -Command "if (([BitConverter]::ToString([Security.Cryptography.SHA256]::Create().ComputeHash([IO.File]::ReadAllBytes('%file%'))).Replace('-','')) -ne 'a395c1e9a6a0f6f9fe35c67f1f665867f66e75cd6cd3b388fe82860731f356d7') { exit 1 }" || goto failed
echo Verified %file%
pause
exit /b 0
:failed
echo Check all three parts and any existing %file% before retrying.
pause
exit /b 1
