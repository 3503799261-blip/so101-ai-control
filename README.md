# SO-101 AI 文字控制台

本项目在原有 Windows SO-101 串口控制台上增加文字控制。输入目标姿态后，控制台读取六轴当前位置，使用 DeepSeek 把文字转换为受约束的动作意图。程序据此生成关节目标，在网页显示变化量和本次专属的执行按钮。操作员点击后，程序再次读取从臂、检查目标和使能状态，再执行原有的软启动轨迹。

## 10 分钟复现

需要 Windows 11、64 位 Python 3.11 或 3.12，以及现代浏览器。测试只用模拟从臂和模拟 DeepSeek 响应。有实机时，再做下面的实机复现。

### 1. 安装依赖（约 3 分钟）

在 Git 仓库的代码目录打开 PowerShell。以下用 Python 3.11，装有 3.12 时可以把第一行改为 `py -3.12 -m venv .venv`。

```powershell
py -3.11 -m venv .venv
& '.\.venv\Scripts\python.exe' -m pip install --only-binary=:all: -r requirements_win11.txt
if (-not (Test-Path -LiteralPath 'config.yaml')) {
    Copy-Item -LiteralPath 'config.example.yaml' -Destination 'config.yaml'
}
```

依赖版本见 [requirements_win11.txt](requirements_win11.txt)。本地页面的 3D 资产随仓库提供。

### 2. 无硬件验证（约 2 分钟）

```powershell
& '.\.venv\Scripts\python.exe' -B read_only_check.py --config config.yaml --preflight
& '.\.venv\Scripts\python.exe' -B -m unittest discover -s tests -v
```

预检会报告配置和可选校准文件状态。测试使用本机临时 HTTP 端口，验证模型请求格式、动作预览、点击后才调度、软件限位、失效按钮、紧急停止与控制页持有权。测试通过时显示 `OK`。

### 3. 打开控制台（约 1 分钟）

```powershell
.\start_console.bat
```

浏览器进入 [本机控制台](http://127.0.0.1:8765)。打开「动作控制 → AI 文字控制 → DeepSeek 设置」，在密码框填写自己的 API 密钥。也可在启动进程中设定 `DEEPSEEK_API_KEY`，参见 [环境变量模板](.env.example)。启用真实 DeepSeek 请求需要网络和自己的可用密钥。指令文字、关节角度和预设名称用于模型推理。

### 4. 实机复现

1. 将 SO-101 从臂接到运行控制台的电脑。在「串口与双臂」选择从臂 COM 并连接，检查六轴读数。若本机已有配置，继续使用实机配置。新设备按 [Windows 硬件配置与限位说明](README_WIN11.md) 配置实际软件限位。
2. 第一次可输入「让夹爪张开」，点击「生成动作按钮」。预期只有夹爪出现在关节变化里，机械臂保持静止。
3. 检查现场活动空间，按页面的原有流程使能，再点击刚生成的按钮。移动结束后，在六轴读数里核对变化。生成后若从臂姿态已变化，需要重新生成。
4. 输入「移动到前探观察」可测试预设目标。对于「伸直」等与机械零位相关的姿态，先在实机上确认一次并保存同名预设，再用自然语言生成该次动作。

程序支持明确的编码器指令，例如「肘部编码器增加 5 度」。也可以说「让夹爪张开一点」或「肘部编码器减少一点」。方向明确时，DeepSeek 会按措辞选择约 2°、5° 或 8° 的幅度。本地程序根据当前位置和剩余软件限位确定实际角度，并在按钮旁标注「自动估算」。

从臂的夹爪开合、预设与关节目标使用同一条本地执行链路。工作台的 3D 视图用于显示，软限位约束关节范围，实机路径仍需现场检查空间。

## 公开浏览

需要公开展示时，由同一个 `app.py` 启动独立的静态浏览入口。浏览器使用项目已有的双臂模型、视角和 3D 工位。真机、摄像头、录制和 DeepSeek 接口由本机控制台提供。

```sh
python -B app.py --public-view-port 18764
```

在 1Panel 的网站中把 `/so101/` 代理到 `http://127.0.0.1:18764/`。保留上游末尾的斜杠，打开网站的 `/so101/` 后可加载该目录下的页面与模型。设备控制端口按 [Windows 运行说明](README_WIN11.md) 在本机使用。

## 代码和演进

```powershell
git log --oneline --reverse
```

- [DeepSeek 协议与指令校验](ai_control.py)处理结构化响应与关节操作。
- [本地规划与运动入口](app.py)读取串口状态，保存本次规划，并为当前控制页提供一次执行。
- [动态动作界面](static/app.js)显示每次生成的变化量与按钮。
- [自动验证](tests/test_ai_control.py)在本地复现模型响应和控制流程。
- [第三方来源](THIRD_PARTY_NOTICES.md)列明机械结构资产和前端库的来源。
