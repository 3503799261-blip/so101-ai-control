@echo off
setlocal EnableExtensions DisableDelayedExpansion
chcp 65001 >nul
cd /d "%~dp0"
if errorlevel 1 goto fail_directory
set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"
set "SO101_PIP_INDEX=https://pypi.tuna.tsinghua.edu.cn/simple"

echo.
echo SO-101 Windows 11 单臂运行包
echo 本入口不会自动连接、校准、上力矩或播放动作。
echo.

if exist ".venv\Scripts\python.exe" goto check_venv
py -3.12 -c "import sys,struct;sys.exit(0 if sys.version_info[:2] in ((3,11),(3,12)) and struct.calcsize('P') == 8 else 1)" >nul 2>nul
if errorlevel 1 goto try_py3
py -3.12 -m venv .venv
if errorlevel 1 goto fail_environment
goto check_venv

:try_py3
py -3 -c "import sys,struct;sys.exit(0 if sys.version_info[:2] in ((3,11),(3,12)) and struct.calcsize('P') == 8 else 1)" >nul 2>nul
if errorlevel 1 goto try_python
py -3 -m venv .venv
if errorlevel 1 goto fail_environment
goto check_venv

:try_python
python -c "import sys,struct;sys.exit(0 if sys.version_info[:2] in ((3,11),(3,12)) and struct.calcsize('P') == 8 else 1)" >nul 2>nul
if errorlevel 1 goto fail_python
python -m venv .venv
if errorlevel 1 goto fail_environment

:check_venv
".venv\Scripts\python.exe" -c "import sys,struct;print('Python:',sys.version.split()[0]);sys.exit(0 if sys.version_info[:2] in ((3,11),(3,12)) and struct.calcsize('P') == 8 else 1)"
if errorlevel 1 goto fail_environment
".venv\Scripts\python.exe" -c "from importlib.metadata import version;assert version('pyserial') == '3.5';assert version('PyYAML') == '6.0.4'" >nul 2>nul
if not errorlevel 1 goto check_dependencies
echo 安装本包依赖：pyserial 和 PyYAML。仅本次命令使用清华源。
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check --only-binary=:all: --index-url "%SO101_PIP_INDEX%" -r requirements_win11.txt
if errorlevel 1 goto fail_dependencies

:check_dependencies
".venv\Scripts\python.exe" -m pip check
if errorlevel 1 goto fail_dependencies
".venv\Scripts\python.exe" read_only_check.py --config config.yaml --preflight
if errorlevel 1 goto fail_preflight

:menu
echo.
echo [1] 只读验机：读取六舵机，不写任何舵机参数
echo [2] 只读导出当前基准快照：保存新的本地 JSON
echo [3] 打开本机控制台：页面启动后仍需明确连接与使能
echo [0] 退出
choice /c 1230 /n /m "请选择（首次建议 1）："
if errorlevel 4 goto finished
if errorlevel 3 goto console
if errorlevel 2 goto snapshot
if errorlevel 1 goto readonly
goto finished

:readonly
call :choose_port
if errorlevel 1 goto fail_port
".venv\Scripts\python.exe" read_only_check.py --config config.yaml %SO101_PORT_ARG% --samples 5
if errorlevel 1 goto fail_readonly
echo 只读验机完成；没有自动进入动作模式。
pause
goto menu

:snapshot
call :choose_port
if errorlevel 1 goto fail_port
for /f "delims=" %%T in ('.venv\Scripts\python.exe -c "import datetime,uuid;print(str(datetime.datetime.now()).replace(':','').replace(' ','-').split('.')[0]+'-'+uuid.uuid4().hex[:8])"') do set "SO101_STAMP=%%T"
if not defined SO101_STAMP goto fail_preflight
".venv\Scripts\python.exe" read_only_check.py --config config.yaml %SO101_PORT_ARG% --samples 1 --export "data\snapshots\baseline-%SO101_STAMP%.json"
if errorlevel 1 goto fail_readonly
echo 快照仅记录当前硬件基准，不会自动成为运动校准，也不会写回舵机。
pause
goto menu

:console
".venv\Scripts\python.exe" app.py --config config.yaml --open-browser
if errorlevel 1 goto fail_console
goto menu

:choose_port
set "SO101_PORT="
set "SO101_PORT_ARG="
".venv\Scripts\python.exe" read_only_check.py --config config.yaml --list-ports
if errorlevel 1 exit /b 1
set /p "SO101_PORT=输入目标 COM 口（例如 COM3，直接回车使用配置匹配）："
".venv\Scripts\python.exe" -c "import os,re,sys;p=os.environ.get('SO101_PORT','');sys.exit(0 if not p or re.fullmatch(r'COM[1-9][0-9]*',p,re.I) else 1)"
if errorlevel 1 exit /b 1
if defined SO101_PORT set "SO101_PORT_ARG=--port %SO101_PORT%"
exit /b 0

:fail_python
echo 未找到可用的 Python 3.12 x64 解释器。
echo 请安装 Windows x64 Python 3.12，启用 Python Launcher 后重新打开本文件。
goto failed
:fail_environment
echo 无法创建或使用本包 .venv。请检查解释器版本、目录写权限与已有环境。
echo 本程序不会自动删除已有 .venv；不要拷贝其他电脑的 Python 环境。
goto failed
:fail_dependencies
echo 依赖安装或检查失败。请保留上方错误，检查网络及清华源对应版本是否可用。
echo 未连接机械臂。请勿通过更换为其他未核验版本强行跳过。
goto failed
:fail_preflight
echo 配置预检失败。请检查上方具体提示；没有本地校准文件本身不会阻止只读验机。
goto failed
:fail_port
echo COM 口选择无效或枚举失败。端口名称应类似 COM3、COM12。
goto failed
:fail_readonly
echo 只读验机没有通过。未自动降级成模拟模式，也不会自动校准或上力矩。
echo 请查看串口占用、USB 驱动、线缆、供电、设备型号与六轴返回状态。
goto failed
:fail_console
echo 控制台退出并报告错误。请检查上方日志；端口占用时不会强杀其他程序。
goto failed
:fail_directory
echo 无法切换到运行包目录。
goto failed
:failed
echo.
echo 操作已停止。请保留本窗口供远程排查。
pause
exit /b 1
:finished
exit /b 0
