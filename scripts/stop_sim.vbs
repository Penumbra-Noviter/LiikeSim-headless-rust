' stop_sim.vbs —— 无窗停止 liikesim-rs 服务端（Windows）
'
' 用法：双击本文件（或 cscript //nologo scripts\stop_sim.vbs）。
' 行为：taskkill /F /T /IM liikesim-rs.exe，全程不弹控制台窗口。
'       进程不存在时静默返回 0（幂等）。

Option Explicit

Dim shell, rc
Set shell = CreateObject("WScript.Shell")

On Error Resume Next
rc = shell.Run("cmd /c taskkill /F /T /IM liikesim-rs.exe >NUL 2>&1", 0, True)
On Error GoTo 0

' 0 = 成功杀掉；非 0 多半是本来就没在跑（幂等，不报错打扰）
WScript.Quit 0
