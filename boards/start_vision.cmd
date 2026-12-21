@echo off
setlocal
cd /d "%~dp0"
if not exist "..\.local-vision\Scripts\python.exe" goto setup
if not exist "..\.local-vision\yolov8n_merged.onnx" goto setup
"..\.local-vision\Scripts\python.exe" -c "import urllib.request as u,json; assert len(json.load(u.urlopen('http://127.0.0.1:18765/api/model',timeout=1))['labels'])==9" >nul 2>nul
if not errorlevel 1 (
  start "" "http://127.0.0.1:18765/#field"
  exit /b 0
)
"..\.local-vision\Scripts\python.exe" vision_server.py --open
if errorlevel 1 pause
exit /b
:setup
echo Missing Python environment or .local-vision\yolov8n_merged.onnx. See README.md.
pause
