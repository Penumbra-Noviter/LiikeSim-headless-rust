' stop_sim.vbs —— 无窗停止 liikesim-rs 服务端（Windows）
'
' 用法（两种等价形式）：
'   1) 双击本文件：默认端口 7000
'   2) cscript //nologo scripts\stop_sim.vbs [端口]
' 行为：taskkill /F /T /IM liikesim-rs.exe，全程不弹控制台窗口。
'
' 退出码语义（T-801-11 修：旧版无条件 `WScript.Quit 0`，把「没杀掉」也报成成功）：
'   0 = 服务确实不在了 —— 杀掉成功，或本来就没在跑（幂等，不打扰）
'   1 = 想杀但**没杀掉**：`taskkill` 非 0（5 拒绝访问 / 128 找不到进程 / 其它）**且**
'       端口仍在 LISTENING。弹窗 + 写日志（cscript //B 下弹窗不可用，日志是唯一可见通道）。
'
' 为什么用两个判据而不是只看 `taskkill` 的退出码：退出码只能回答「taskkill 干了什么」，
' 回答不了「服务还在不在」。`128`（找不到进程）在「本来就没在跑」时是正常态，
' 在「别的会话/别的用户下还跑着同名进程」时却是危险态 —— 两者的区别只有端口能看出来。
' 反过来 `0` 也不保证端口空出来（同名进程不止一个、或杀掉后又起了一个）。

Option Explicit

Dim shell, fso, here, root, port, portNum, rc, pat, portProbe
Dim i, listening, msg

Set shell = CreateObject("WScript.Shell")
Set fso = CreateObject("Scripting.FileSystemObject")
here = fso.GetParentFolderName(WScript.ScriptFullName)     ' <repo>\scripts
root = fso.GetParentFolderName(here)                        ' <repo>

port = "7000"
If WScript.Arguments.Count >= 1 Then port = WScript.Arguments(0)

' 失败可见性：写日志 + 弹窗 + exit 1。MsgBox 用 On Error Resume Next 包住 ——
' `cscript //B`（批量模式）下弹窗不可用，不包会以「运行时错误」中断并让退出码变 0
' （与 start_sim.vbs 的 Fail 同一处置与同一理由）。
Sub ReportFail(msgText)
    Dim f, logFile
    On Error Resume Next
    If portNum > 0 And fso.FolderExists(root & "\runs") Then
        logFile = root & "\runs\server_" & portNum & ".log"
        Set f = fso.OpenTextFile(logFile, 8, True)
        f.WriteLine "[" & Now & "] stop_sim FAILED: " & msgText
        f.Close
    End If
    MsgBox msgText, 48, "stop_sim"
    On Error GoTo 0
    WScript.Quit 1
End Sub

portNum = 0
If Not IsNumeric(port) Then ReportFail "端口不是数字：" & port
portNum = CLng(port)
If portNum < 1 Or portNum > 65535 Then ReportFail "端口超出范围（1..65535）：" & port

' ---- 判据 1：taskkill 的退出码（0=成功 / 5=拒绝访问 / 128=找不到进程）----
rc = -1
On Error Resume Next
rc = shell.Run("cmd /c taskkill /F /T /IM liikesim-rs.exe >NUL 2>&1", 0, True)
On Error GoTo 0

' ---- 判据 2：端口是否仍在 LISTENING（与 start_sim.vbs 同一个探测串）----
pat = ":" & portNum & " "
portProbe = "cmd /c netstat -ano -p TCP | findstr /C:""" & pat & """ | findstr /C:""LISTENING"" >NUL 2>&1"

' 进程退出后监听 socket 的关闭是异步的 ⇒ 最多等 2 s 再下结论，避免把正常收尾判成失败。
listening = True
For i = 1 To 10
    If shell.Run(portProbe, 0, True) <> 0 Then
        listening = False
        Exit For
    End If
    WScript.Sleep 200
Next

If Not listening Then
    ' 端口空闲 = 服务确实不在了（杀掉成功 / 本来就没在跑）⇒ 幂等成功。
    ' taskkill 的 rc=128（找不到进程）在这里属于预期结果，不报错。
    WScript.Quit 0
End If

' 走到这里：端口仍被占用 —— 用户以为停了、其实没停，这正是旧版会静默吞掉的场景。
msg = "端口 " & portNum & " 仍在 LISTENING：liikesim-rs 没有停下来。" & vbCrLf & vbCrLf
If rc = 0 Then
    msg = msg & "taskkill 报告成功（退出码 0），但端口仍被占用 —— " & _
          "常见原因：占着该端口的是**别的进程**（不是 liikesim-rs.exe），或服务被外部重新拉起。"
Else
    msg = msg & "taskkill 退出码 " & rc & "（0=成功 / 5=拒绝访问 / 128=找不到进程）：" & vbCrLf & _
          "· 5    ⇒ 服务以更高权限（管理员）启动，请用管理员身份重跑本脚本；" & vbCrLf & _
          "· 128  ⇒ 当前会话里没有 liikesim-rs.exe，但端口被别的进程占着；" & vbCrLf & _
          "· 其它 ⇒ 见日志尾部的 taskkill 输出。"
End If
msg = msg & vbCrLf & vbCrLf & "查占用者：netstat -ano -p TCP | findstr :" & portNum & _
      "（末列是 PID，再 taskkill /F /PID <PID>）"
ReportFail msg
