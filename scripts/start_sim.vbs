' start_sim.vbs —— 无窗启动 liikesim-rs 服务端（Windows，用户 2026-12-05 需求：开启仿真时不弹控制台黑窗）
'
' 用法（三种等价形式，任选其一）：
'   1) 双击本文件：默认 --net <训练程序路网> --dt 0.1 --port 7000
'   2) cscript //nologo scripts\start_sim.vbs [路网.xml] [端口]
'   3) wscript scripts\start_sim.vbs [路网.xml] [端口] [exe 路径]
'
' 输出：追加写到 runs\server_<端口>.log（stdout + stderr），不弹控制台。
' 停止：双击 scripts\stop_sim.vbs（或 taskkill /F /IM liikesim-rs.exe）。
'
' 失败可见性（波末增量审核 A-1）：端口非法/端口被占用/路网不存在/启动超时都会弹窗报错并给日志尾部，
' **不再静默 exit 0**——「起了但没起来」是最难查的一类问题。
'
' 为什么用 .vbs：`WScript.Shell.Run(cmd, 0, False)` 的第二个参数 0 = 隐藏窗口；
' 这是 Windows 上双击即可、且**完全不闪控制台**的最短路径（.bat/.cmd 自身必然先开一个控制台）。

Option Explicit

Dim fso, shell, here, root, exePath, netPath, port, portNum, args
Dim logDir, logPath, cmd, rc, i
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

' ---- 失败可见性（同时写进日志，便于无交互排查）----
' MsgBox 用 On Error Resume Next 包住：cscript //B（批量模式）下弹窗不可用，若不包会以「运行时错误」
' 静默中断并让退出码变成 0（实测：//B + MsgBox 的脚本一律 exit 0）——那样失败又变回不可见。
Sub Fail(msg)
    Dim f
    On Error Resume Next
    If fso.FolderExists(logDir) Then
        Set f = fso.OpenTextFile(logPath, 8, True)
        f.WriteLine "[" & Now & "] start_sim FAILED: " & msg
        f.Close
    End If
    MsgBox msg, 16, "start_sim"
    On Error GoTo 0
    WScript.Quit 1
End Sub

' 日志尾部（最后 20 行），失败时随消息一起给
Function LogTail()
    Dim f, line, out, n
    out = ""
    On Error Resume Next
    If fso.FileExists(logPath) Then
        Set f = fso.OpenTextFile(logPath, 1)
        n = 0
        Do Until f.AtEndOfStream
            line = f.ReadLine
            n = n + 1
            If n > 20 Then line = line     ' 保留原行，靠 max 控制累计
            out = out & line & vbCrLf
        Loop
        f.Close
        ' 只保留最后 20 行
        Dim arr
        arr = Split(out, vbCrLf)
        If UBound(arr) > 20 Then
            out = ""
            For n = UBound(arr) - 20 To UBound(arr)
                If arr(n) <> "" Then out = out & arr(n) & vbCrLf
            Next
        End If
    End If
    On Error GoTo 0
    LogTail = out
End Function

If Not IsNumeric(port) Then Fail "端口不是数字：" & port
portNum = CLng(port)
If portNum < 1 Or portNum > 65535 Then Fail "端口超出范围（1..65535）：" & port

logDir = root & "\runs"
If Not fso.FolderExists(logDir) Then fso.CreateFolder(logDir)
logPath = logDir & "\server_" & portNum & ".log"

If Not fso.FileExists(exePath) Then Fail "找不到服务端：" & exePath & "（请先 cargo build --release）"
If Not fso.FileExists(netPath) Then Fail "找不到路网文件：" & netPath & vbCrLf & "用法：cscript //nologo scripts\start_sim.vbs <路网.xml> [端口]"

' 端口已占用 ⇒ 直接报错（避免「以为起了、其实连的是别人」）
Dim pat, portProbe
pat = ":" & portNum & " "
portProbe = "cmd /c netstat -ano -p TCP | findstr /C:""" & pat & """ | findstr /C:""LISTENING"" >NUL 2>&1"
rc = shell.Run(portProbe, 0, True)
If rc = 0 Then
    Fail "端口 " & portNum & " 已被占用（可能已有服务在跑）。" & vbCrLf & _
         "先 scripts\stop_sim.vbs 或换端口：cscript //nologo scripts\start_sim.vbs """ & netPath & """ 7001"
End If

' cmd /c 负责两个重定向；外层 0 = 隐藏窗口，False = 不等待（服务常驻）。
cmd = "cmd /c """"" & exePath & """ serve --net """ & netPath & """ --dt 0.1 --port " & portNum & " >> """ & logPath & """ 2>&1"""
shell.Run cmd, 0, False

' 启动确认（最多 ~10 s）：没进 LISTENING 就报错并给日志尾部
rc = 1
For i = 1 To 20
    WScript.Sleep 500
    rc = shell.Run(portProbe, 0, True)
    If rc = 0 Then Exit For
Next

If rc <> 0 Then
    Fail "服务端 10 s 内未在端口 " & portNum & " 上监听。" & vbCrLf & vbCrLf & _
         "日志（" & logPath & "）尾部：" & vbCrLf & LogTail()
End If

' 成功：静默退出（双击场景不打扰）
WScript.Quit 0
