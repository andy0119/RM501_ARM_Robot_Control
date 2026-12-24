# RM-501 一鍵安裝：下載程式、裝 Python 和套件、在桌面放捷徑。不會動到手臂，也不會安裝 NI 驅動。
# 用法 (貼到 cmd)：powershell -NoProfile -ExecutionPolicy Bypass -Command "irm https://raw.githubusercontent.com/andy0119/RM501_ARM_Robot_Control/main/install.ps1 | iex"
# 已經裝過的話會更新成最新版，homing.json、照片和紀錄都會留著。
function Install-RM501 {
    $ErrorActionPreference = 'Stop'
    $ProgressPreference = 'SilentlyContinue'
    [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor 3072
    $dir = 'C:\RM501_Python'
    if ($env:RM501_DIR) { $dir = $env:RM501_DIR }
    $tmp = Join-Path ([IO.Path]::GetTempPath()) ('rm501_' + [Guid]::NewGuid().ToString('N'))
    try {
        Write-Host "[1/3] 下載程式到 $dir"
        New-Item -ItemType Directory -Path $tmp | Out-Null
        $zip = Join-Path $tmp 'rm501.zip'
        Invoke-WebRequest -UseBasicParsing -Uri 'https://github.com/andy0119/RM501_ARM_Robot_Control/archive/refs/heads/main.zip' -OutFile $zip
        Expand-Archive -Path $zip -DestinationPath $tmp
        $src = (Get-ChildItem -Path $tmp -Directory | Select-Object -First 1).FullName
        New-Item -ItemType Directory -Force -Path $dir | Out-Null
        $old = Join-Path $dir 'rm501/config.py'
        $new = Join-Path $src 'rm501/config.py'
        if ((Test-Path $old) -and (Get-FileHash $old).Hash -ne (Get-FileHash $new).Hash) {
            $keep = Join-Path $dir ('config_old_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.py')
            Copy-Item $old $keep
            Write-Host "  原本的設定不一樣，已備份成 $keep"
        }
        foreach ($f in Get-ChildItem -Path (Join-Path $src 'tasks') -File) {     # 附的任務如果改過，舊的留成 .bak
            $old = Join-Path $dir ('tasks/' + $f.Name)
            if ((Test-Path $old) -and (Get-FileHash $old).Hash -ne (Get-FileHash $f.FullName).Hash) { Copy-Item $old ($old + '.bak') -Force }
        }
        Get-ChildItem -Path $src -Force | Copy-Item -Destination $dir -Recurse -Force

        Write-Host '[2/3] 安裝 Python 和套件'
        & (Join-Path $dir '0_install.exe') --no-wait
        if ($LASTEXITCODE -ne 0) { throw '有東西沒裝好，請看上面 [X] 的地方。檢查網路後再執行一次' }

        Write-Host '[3/3] 在桌面放捷徑 RM501'
        $s = (New-Object -ComObject WScript.Shell).CreateShortcut((Join-Path ([Environment]::GetFolderPath('Desktop')) 'RM501.lnk'))
        $s.TargetPath = Join-Path $dir 'RM501.bat'
        $s.WorkingDirectory = $dir
        $s.WindowStyle = 7
        $s.Save()

        Write-Host ''
        Write-Host '安裝完成。按兩下桌面的 RM501 就能開啟，一開始是模擬。' -ForegroundColor Green
        if (-not (Test-Path (Join-Path $dir 'homing.json'))) {
            Write-Host "要接真的手臂，還要把原本電腦的 homing.json 複製到 $dir" -ForegroundColor Yellow
        }
        if (-not (Test-Path (Join-Path $env:SystemRoot 'System32\NiFpga.dll'))) {
            Write-Host '這台沒有 NI 驅動，只能用模擬。要接真的手臂請另外安裝 NI CompactRIO 18.5 (Windows 10)：' -ForegroundColor Yellow
            Write-Host '  https://www.ni.com/en/support/downloads/drivers/download.ni-compactrio.html'
        }
    } catch {
        Write-Host "沒有安裝完成：$($_.Exception.Message)" -ForegroundColor Red
    } finally {
        if (Test-Path $tmp) { Remove-Item -Recurse -Force $tmp }
    }
}
Install-RM501
