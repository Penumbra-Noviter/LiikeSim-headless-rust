' start_sim.vbs —— 无窗启动 liikesim-rs 服务端（Windows，用户 2026-12-05 需求：开启仿真时不弹控制台黑窗）
'
' 用法（三种等价形式，任选其一）：
'   1) 双击本文件：默认 --net <训练程序路网> --dt 0.1 --port 7000
'   2) cscript //nologo scripts\start_sim.vbs [路网.xml] [端口]
'   3) wscript scripts\start_sim.vbs [路网.xml] [端口] [exe 路径]
'
' 输出：追加写到 runs\server_<端口>.log（stdout + stderr），不再弹窗。
' 停止：双击 scripts\stop_sim.vbs（或 taskkill /F /IM liikesim-rs.exe）。
'
' 为什么用 .vbs：`WScript.Shell.Run(cmd, 0, False)` 的第二个参数 0 = 隐藏窗口；
' 这是 Windows 上双击即可、且**完全不闪控制台**的最短路径（.bat/.cmd 自身必然先开一个控制台）。

Option Explicit

Dim fso, shell, here, root, exePath, netPath, port, args, logDir, logPath, cmd
Set fso = CreateObject("Scripting.FileSystemObject")
Set shell = CreateObject("WScript.Shell")
here = fso.GetParentFolderName(WScript.ScriptFullName)     ' <repo>\scripts
root = fso.GetParentFolderName(here)                        ' <repo>

exePath = root & "\target\release\liikesim-rs.exe"
netPath = "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml"
port = "7000"

If WScript.Arguments.Count >= 1 Then netPath = WScript.Arguments(0)
If WScript.Arguments.Count >= 2 Then port = WScript.Arguments(1)
If WScript.Arguments.Count >= 3 Then exePath = WScript.Arguments(2)

If Not fso.FileExists(exePath) Then
    MsgBox "找不到服务端：" & exePath & vbCrLf & "请先 cargo build --release。", 16, "start_sim"
    WScript.Quit 1
End If

logDir = root & "\runs"
If Not fso.FolderExists(logDir) Then fso.CreateFolder(logDir)
logPath = logDir & "\server_" & port & ".log"

' cmd /c 负责两个重定向；外层 0 = 隐藏窗口，False = 不等待（服务常驻）。
cmd = "cmd /c """"" & exePath & """ serve --net """ & netPath & """ --dt 0.1 --port " & port & " >> """ & logPath & """ 2>&1"""
shell.Run cmd, 0, False
