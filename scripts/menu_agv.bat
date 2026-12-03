@echo off
setlocal
cd /d "%~dp0"
title AGV - Painel Principal

:MENU
cls
echo ======================================================================
echo                     PAINEL DE CONTROLE DO AGV (ROS 2)
echo ======================================================================
echo.
echo   [1] Abrir Terminal Interativo ROS 2 (bash dentro do container)
echo   [2] Visualizar Robo no RViz 2 (Odometria, Rodas e Pista)
echo   [3] Iniciar SIMULACAO COMPLETA no Gazebo (Pista + Robo + Visao)
echo   [4] Ver Camera e Deteccao de Linha (rqt_image_view)
echo.
echo   -------------------------- COMANDOS DO AGV -------------------------
echo   [5] Mandar o Robo SEGUIR A LINHA (START)
echo   [6] Mandar o Robo PARAR IMEDIATAMENTE (STOP)
echo   [7] Abrir Painel Interativo de Missoes (agv_cmd)
echo   [J] Controlar Robo por JOYSTICK USB (Simulado ou Real)
echo   [W] Abrir DASHBOARD WEB no Navegador (Telemetria, HMI e Video)
echo.
echo   ===================== RASPBERRY PI (ROBO REAL) =====================
echo   [R] Conectar via SSH na Raspberry Pi (Terminal Remoto)
echo   [D] Fazer DEPLOY do Codigo para a Raspberry Pi (Escolher IP)
echo   [E] Reconhecer / Diagnosticar ESP32 na Raspberry Pi (USB/Serial)
echo   [L] Ver Logs ao Vivo da Raspberry Pi (Docker / ROS 2)
echo.
echo   -------------------------- FERRAMENTAS -----------------------------
echo   [8] Recompilar o Workspace (colcon build)
echo   [9] Baixar Atualizacoes do GitHub (git pull + docker + build)
echo   [U] Subir Atualizacoes para o GitHub (git add + commit + push)
echo   [G] Testar e Verificar Aceleracao da GPU (AMD / D3D12)
echo   [Z] Comandos Rapidos do Gazebo (Janela Externa: Hot-Reload, Luz, Teleporte)
echo   [0] Sair
echo ======================================================================
choice /C 123456789GZUJWRDEL0 /N /M "Digite a opcao: "

if errorlevel 19 goto SAIR
if errorlevel 18 goto CMD_RPI_LOGS
if errorlevel 17 goto CMD_RPI_ESP32
if errorlevel 16 goto CMD_RPI_DEPLOY
if errorlevel 15 goto CMD_RPI_SSH
if errorlevel 14 goto CMD_DASHBOARD
if errorlevel 13 goto CMD_JOYSTICK
if errorlevel 12 goto CMD_PUSH
if errorlevel 11 goto CMD_GAZEBO
if errorlevel 10 goto CMD_GPU
if errorlevel 9 goto CMD_UPDATE
if errorlevel 8 goto CMD_BUILD
if errorlevel 7 goto CMD_PANEL
if errorlevel 6 goto CMD_STOP
if errorlevel 5 goto CMD_START
if errorlevel 4 goto CMD_CAM
if errorlevel 3 goto CMD_SIM
if errorlevel 2 goto CMD_RVIZ
if errorlevel 1 goto CMD_TERMINAL
goto MENU

:CMD_TERMINAL
call entrar_container.bat
goto MENU

:CMD_RVIZ
call 1_ver_robo_rviz.bat
goto MENU

:CMD_SIM
call 2_iniciar_simulacao.bat
goto MENU

:CMD_CAM
call 3_ver_camera.bat
goto MENU

:CMD_START
call 4_agv_start.bat
goto MENU

:CMD_STOP
call 5_agv_stop.bat
goto MENU

:CMD_PANEL
call 6_painel_interativo.bat
goto MENU

:CMD_DASHBOARD
call 8_abrir_dashboard.bat
goto MENU

:CMD_JOYSTICK
call controlar_joystick.bat
goto MENU

:CMD_RPI_SSH
call conectar_ssh_rpi.bat
goto MENU

:CMD_RPI_DEPLOY
call "%~dp0..\deploy_rpi.bat"
goto MENU

:CMD_RPI_ESP32
call diagnosticar_esp32_rpi.bat
goto MENU

:CMD_RPI_LOGS
call ver_logs_rpi.bat
goto MENU

:CMD_BUILD
call compilar.bat
goto MENU

:CMD_UPDATE
call atualizar_projeto.bat
goto MENU

:CMD_PUSH
call subir_atualizacoes.bat
goto MENU

:CMD_GPU
call verificar_gpu.bat
goto MENU

:CMD_GAZEBO
call 7_menu_gazebo.bat
goto MENU

:CMD_SAIR
:SAIR
exit /b 0
