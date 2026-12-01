@echo off
chcp 65001 >nul
title Dieu Khien Tay May Bang Cu Chi Ban Tay - UET Robotics
color 0B
echo ============================================================================
echo    DIEU KHIEN CANH TAY ROBOT 5-DOF BANG CU CHI BAN TAY (AI MEDIAPIPE)
echo ============================================================================
echo  1. Co the mo len vay tay thu ngay bang webcam laptop (Che do Mo phong).
echo  2. De robot chay that: Bat Wi-Fi "RobotArm" (MK: 12345678) va dong tab web.
echo  3. Trong man hinh camera: Bam [SPACE] de BAT / TAM DUNG dieu khien robot!
echo ============================================================================
echo.
cd /d "%~dp0"
python -u hand_gesture_control.py
pause
