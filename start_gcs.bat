@echo off
title AeroLink-24 Tactical Ground Control Station
echo ============================================================
echo   AeroLink-24 Tactical Fixed-Wing GCS
echo   Starting server at http://127.0.0.1:8080 ...
echo ============================================================
start "" http://127.0.0.1:8080
python "%~dp0gcs_app\server.py"
pause
