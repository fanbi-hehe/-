@echo off
setlocal
cd /d "%~dp0"
title WiFi 中继(无帧) - 车 8081 到 助手 8080，只记日志/CSV

rem ---- 找 python -------------------------------------------------------------
rem 注意: 不能只看 where python —— 微软商店的 App Execution Alias 也叫 python,
rem 跑起来只会弹商店报错。所以一律先真跑一句 -c "import sys" 验证。
set "PY="
if exist "%USERPROFILE%\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe" (
  set "PY=%USERPROFILE%\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe"
)
if not defined PY (
  py -3 -c "import sys" >nul 2>nul && set "PY=py -3"
)
if not defined PY (
  python -c "import sys" >nul 2>nul && set "PY=python"
)
if not defined PY (
  echo [错误] 没找到 python，也没找到 DSH 自带的解释器。
  echo        装一个 Python 3，或者把 python.exe 加进 PATH。
  pause
  exit /b 1
)

rem ---- 端口体检 --------------------------------------------------------------
netstat -an | findstr /c:":8081" | findstr /c:"LISTENING" >nul 2>nul
if not errorlevel 1 (
  echo [提示] 8081 已在监听，可能已经有一个中继在跑。
  echo        继续会绑定失败，先把旧窗口 Ctrl+C 关掉。
  echo.
)
netstat -an | findstr /c:":8080" | findstr /c:"LISTENING" >nul 2>nul
if errorlevel 1 (
  echo [警告] 8080 没人监听：逐飞助手的 TCP 服务还没开。
  echo        中继能起来，但车连上后转不到助手，图像不会出来。
  echo        先去助手点开 TCP 服务，再回来跑这个。
  echo.
)

echo ============================================================
echo   车 WiFi 中继：无帧模式（不写 frames\，日志/CSV 照旧）
echo   车 --TCP--^> 本机 8081 --^TCP--^> 助手 8080
echo   日志: %~dp0logs\serial_*.log   (车端文本 T/RSET/R/RCLR)
echo   CSV : %~dp0logs\osc_*.csv     (示波器 16 通道, 50 Hz)
echo   存图: 关（本 bat 已内置 --no-frames，磁盘不再涨 ~17 MB/分钟）
echo         想看图像: 用 启动中继.bat；助手窗口看图和存盘无关，照旧能看
echo   顺序: 助手 TCP 服务 -> 本窗口 -> 最后给车上电/复位
echo   注意: 助手仍要开 —— 中继连不上 8080 会主动把车的连接断掉
echo         只想要日志不要 CSV: 再加 --no-csv
echo   停止: Ctrl+C
echo   ----------------------------------------------------------
echo   这个窗口就是终端：敲命令回车即发到车上
echo     ? 查元素状态   b 查速度   w/x 加减速   r 发车   s 停车
echo   ----------------------------------------------------------
echo   车连不上时，管理员窗口跑一次防火墙放行:
echo   netsh advfirewall firewall add rule name="Car relay 8081" dir=in action=allow protocol=TCP localport=8081
echo ============================================================
echo.

%PY% -u "%~dp0tools\wifi_relay.py" --no-frames %*

echo.
echo [中继已退出] 如果上面有报错，把窗口内容截给我。
pause
