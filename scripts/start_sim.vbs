' start_sim.vbs —— 无窗启动 liikesim-rs 服务端（Windows，用户 2026-12-05 需求：开启仿真时不弹控制台黑窗）
'
' 用法（三种等价形式，任选其一）：
'   1) 双击本文件：默认 --net <训练程序路网> --dt 0.1 --port 7000
'   2) cscript //nologo scripts\start_sim.vbs [路网.xml] [端口] [exe 路径]
'   3) wscript scripts\start_sim.vbs [路网.xml] [端口] [exe 路径]
'
'   参数按位置读取，与 cscript / wscript 调用形式无关：三种形式都支持最多 3 个可选参数。
'
' 输出：追加写到 runs\server_<端口>.log（stdout + stderr），不弹控制台。
'       端口拼不出数字时（如 "abc"）退化为固定名 runs\server_start_sim.log。
' 停止：双击 scripts\stop_sim.vbs（或 taskkill /F /IM liikesim-rs.exe）。
'
' 失败可见性（波末增量审核 A-1）：端口非法/端口被占用/路网不存在/启动超时都会弹窗报错并给日志尾部，
' **不再静默 exit 0**——「起了但没起来」是最难查的一类问题。
'
' 平台事实（TD-89 实测，不要重新踩）：
'   · `cscript //B`（批量/无人值守）下**裸 MsgBox 会让脚本静默终止、退出码变成 0** ⇒
'     Fail 里的 MsgBox 必须包 `On Error Resume Next`，否则失败又变回「看不见的成功」；
'     无人值守调用**不能只看退出码，必须读日志**（日志是唯一可见通道）。
'   · 同一模式下 `WScript.Echo` 的输出也被抑制（实测：`//B` 下裸 Echo 无 stdout）
'     ⇒ 无人值守时日志是**唯一**通道；Fail 里的 Echo 只能在非批量 cscript 下看到。
'   · 日志目录与日志文件名必须在**任何一条** Fail 之前确定 —— 旧版把 logDir 放在端口校验之后，
'     端口写错时 Fail 的守卫因目录变量为空而跳过写日志（实测：该分支日志长度 138→138 无变化）。
'   · 每条失败分支的形态统一为「写日志 + 弹窗 + 非零 Quit」，不允许静默成功。
'
' 为什么用 .vbs：`WScript.Shell.Run(cmd, 0, False)` 的第二个参数 0 = 隐藏窗口；
' 这是 Windows 上双击即可、且**完全不闪控制台**的最短路径（.bat/.cmd 自身必然先开一个控制台）。

Option Explicit

Dim fso, shell, here, root, exePath, netPath, port, portNum, args
Dim logDir, logPath, cmd, rc, i, convErr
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
' 分发包（dist 解压后的布局）里 exe 在包根目录、不在 target\release：
' 仅在没显式传第 3 个参数且默认路径不存在时，回退到 <包根>\liikesim-rs.exe
If WScript.Arguments.Count < 3 And Not fso.FileExists(exePath) Then
  If fso.FileExists(root & "\liikesim-rs.exe") Then exePath = root & "\liikesim-rs.exe"
End If

' ---- 失败可见性（同时写进日志，便于无交互排查）----
' MsgBox 用 On Error Resume Next 包住：cscript //B（批量模式）下弹窗不可用，若不包会以「运行时错误」
' 静默中断并让退出码变成 0（实测：//B + MsgBox 的脚本一律 exit 0）——那样失败又变回不可见。
Sub Fail(msg)
    Dim f, logged
    logged = False
    On Error Resume Next
    logDir = EnsureLogDir()                        ' 目录不存在就先建（建目录逻辑的唯一出处）
    Err.Clear
    Set f = fso.OpenTextFile(logPath, 8, True)
    If Err.Number = 0 Then
        f.WriteLine "[" & Now & "] start_sim FAILED: " & msg
        f.Close
        logged = True
    End If
    Err.Clear
    ' 日志确实写不出（目录不可写等）时的兜底通道。放在 MsgBox 之前：超时或无人值守环境下
    ' 弹窗可能阻塞或不可见，先输出消息才能被管道/重定向捕到。
    If Not logged Then WScript.Echo "start_sim FAILED: " & msg
    Err.Clear
    MsgBox msg, 16, "start_sim"
    Err.Clear
    On Error GoTo 0
    WScript.Quit 1
End Sub

' 日志目录（建目录逻辑的**唯一出处**：正文与 Fail 共用，不再两处各写一份且可能不一致）
Function EnsureLogDir()
    Dim d
    d = root & "\runs"
    On Error Resume Next
    If Not fso.FolderExists(d) Then fso.CreateFolder(d)
    On Error GoTo 0
    EnsureLogDir = d
End Function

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

' ---- 日志路径必须**先于任何 Fail** 确定 ----
' TD-89：旧版把 logDir 放在端口校验之后 ⇒ 端口写错时 Fail 的守卫因目录变量为空而跳过写日志。
logDir = EnsureLogDir()
logPath = logDir & "\server_start_sim.log"      ' 端口拼不出数字时的固定退化名

If Not IsNumeric(port) Then Fail "端口不是数字：" & port

' CLng 必须先拦溢出（"1e99"、20 位数字）：溢出会抛运行时错误，在 //B 下静默 exit 0 ——
' 正是本票要消灭的形态。包 On Error 取错误号，复位后再走 Fail，不让它逃成「静默成功」。
convErr = 0
On Error Resume Next
portNum = CLng(port)
convErr = Err.Number
Err.Clear
On Error GoTo 0
If convErr <> 0 Then Fail "端口无法转成整数（超出 CLng 范围或格式非法）：" & port

' CLng 成功后才把文件名带上数字（便于按参数定位日志；超范围时也保留数字）
logPath = logDir & "\server_" & portNum & ".log"
If portNum < 1 Or portNum > 65535 Then Fail "端口超出范围（1..65535）：" & port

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
