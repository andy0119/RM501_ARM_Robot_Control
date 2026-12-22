/* RM-501 一鍵安裝：Python、需要的套件，並檢查 NI 和相機驅動。
   編譯: x86_64-w64-mingw32-gcc -O2 -municode -static -s setup.c setup.res -o 0_install.exe -lurlmon -lole32 -lshell32 -lwintrust -lcrypt32 -ladvapi32 */
#define _WIN32_WINNT 0x0601
#include <windows.h>
#include <shellapi.h>
#include <softpub.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <urlmon.h>
#include <wincrypt.h>
#include <wintrust.h>

static int zh, waitkey = 1;
#define T(a, b) (zh ? L##a : L##b)
static WCHAR py[1024];                      /* python.exe 的完整路徑 */

static void say(const WCHAR *f, ...) {
    WCHAR w[2048];
    char u[6144];
    DWORD n;
    HANDLE h = GetStdHandle(STD_OUTPUT_HANDLE);
    va_list a;
    va_start(a, f);
    _vsnwprintf(w, 2047, f, a);
    w[2047] = 0;
    va_end(a);
    if (!WriteConsoleW(h, w, (DWORD)wcslen(w), &n, NULL)) {
        int k = WideCharToMultiByte(CP_UTF8, 0, w, -1, u, sizeof u, NULL, NULL);
        if (k > 1) WriteFile(h, u, k - 1, &n, NULL);
    }
}

/* 執行並等它結束，回傳結束代碼 (-1 = 開不起來)。out 有給就收集輸出，不顯示。 */
static int run(WCHAR *cmd, char *out, int size, DWORD ms) {
    STARTUPINFOW si = {sizeof si};
    PROCESS_INFORMATION pi;
    SECURITY_ATTRIBUTES sa = {sizeof sa, NULL, TRUE};
    HANDLE f = INVALID_HANDLE_VALUE, nul = INVALID_HANDLE_VALUE;
    WCHAR dir[MAX_PATH], tmp[MAX_PATH];
    DWORD code = (DWORD)-1, n = 0;
    if (out) {
        out[0] = 0;
        GetTempPathW(MAX_PATH, dir);
        if (!GetTempFileNameW(dir, L"rm5", 0, tmp)) return -1;
        f = CreateFileW(tmp, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, &sa, CREATE_ALWAYS, FILE_ATTRIBUTE_TEMPORARY, NULL);
        nul = CreateFileW(L"NUL", GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, &sa, OPEN_EXISTING, 0, NULL);
        si.dwFlags = STARTF_USESTDHANDLES;
        si.hStdInput = nul;
        si.hStdOutput = f;
        si.hStdError = nul;
    }
    if (CreateProcessW(NULL, cmd, NULL, NULL, TRUE, 0, NULL, NULL, &si, &pi)) {
        if (WaitForSingleObject(pi.hProcess, ms) == WAIT_TIMEOUT) TerminateProcess(pi.hProcess, 1);
        GetExitCodeProcess(pi.hProcess, &code);
        CloseHandle(pi.hProcess);
        CloseHandle(pi.hThread);
    }
    if (out) {
        if (f != INVALID_HANDLE_VALUE) {
            SetFilePointer(f, 0, NULL, FILE_BEGIN);
            ReadFile(f, out, size - 1, &n, NULL);
            out[n] = 0;
            CloseHandle(f);
        }
        if (nul != INVALID_HANDLE_VALUE) CloseHandle(nul);
        DeleteFileW(tmp);
    }
    return (int)code;
}

/* 這個 Python 能不能用：64 位元、3.8 以上、有 tkinter。可以的話把完整路徑存進 py。 */
static int try_python(const WCHAR *exe) {
    WCHAR cmd[2048];
    char out[2048], *s, *e;
    _snwprintf(cmd, 2047, L"%s -c \"import sys,tkinter;sys.stdout.buffer.write((chr(1)+sys.executable+chr(2)).encode('utf-8')) "
                          L"if sys.maxsize>2**32 and sys.version_info>=(3,8) else sys.exit(3)\"", exe);
    cmd[2047] = 0;
    if (run(cmd, out, sizeof out, 30000) != 0) return 0;
    s = strchr(out, 1);
    e = strchr(out, 2);
    if (!s || !e || e <= s + 1) return 0;
    *e = 0;
    return MultiByteToWideChar(CP_UTF8, 0, s + 1, -1, py, 1024) > 0;
}

static int find_python(void) {
    static const WCHAR *ver[] = {L"312", L"313", L"311", L"310", L"39", L"38"};
    WCHAR p[1200], e[1100];
    int i;
    if (try_python(L"python") || try_python(L"py -3")) return 1;
    for (i = 0; i < 6; i++) {               /* 剛裝好時 PATH 還沒更新，直接到預設位置找 */
        _snwprintf(p, 1199, L"%%LOCALAPPDATA%%\\Programs\\Python\\Python%s\\python.exe", ver[i]);
        ExpandEnvironmentStringsW(p, e, 1100);
        _snwprintf(p, 1199, L"\"%s\"", e);
        if (GetFileAttributesW(e) != INVALID_FILE_ATTRIBUTES && try_python(p)) return 1;
    }
    return 0;
}

/* 下載的檔案要有 Python 官方的數位簽章才執行。 */
static int signed_by_python(const WCHAR *file) {
    WINTRUST_FILE_INFO fi = {sizeof fi, file, NULL, NULL};
    WINTRUST_DATA wd;
    GUID act = WINTRUST_ACTION_GENERIC_VERIFY_V2;
    int good = 0;
    memset(&wd, 0, sizeof wd);
    wd.cbStruct = sizeof wd;
    wd.dwUIChoice = WTD_UI_NONE;
    wd.fdwRevocationChecks = WTD_REVOKE_NONE;
    wd.dwUnionChoice = WTD_CHOICE_FILE;
    wd.pFile = &fi;
    wd.dwStateAction = WTD_STATEACTION_VERIFY;
    if (WinVerifyTrust((HWND)INVALID_HANDLE_VALUE, &act, &wd) == 0) {
        CRYPT_PROVIDER_DATA *d = WTHelperProvDataFromStateData(wd.hWVTStateData);
        CRYPT_PROVIDER_SGNR *s = d ? WTHelperGetProvSignerFromChain(d, 0, FALSE, 0) : NULL;
        CRYPT_PROVIDER_CERT *c = s ? WTHelperGetProvCertFromChain(s, 0) : NULL;
        WCHAR n[256] = L"";
        if (c) CertGetNameStringW(c->pCert, CERT_NAME_SIMPLE_DISPLAY_TYPE, 0, NULL, n, 256);
        good = wcscmp(n, L"Python Software Foundation") == 0;
    }
    wd.dwStateAction = WTD_STATEACTION_CLOSE;
    WinVerifyTrust((HWND)INVALID_HANDLE_VALUE, &act, &wd);
    return good;
}

/* python.org 公布的檢查碼 (MD5)。 */
static int same_md5(const WCHAR *file, const char *want) {
    HANDLE f = CreateFileW(file, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, 0, NULL);
    HCRYPTPROV p = 0;
    HCRYPTHASH h = 0;
    BYTE b[65536], d[16];
    char hex[33] = "";
    DWORD n, k = 16, i;
    if (f == INVALID_HANDLE_VALUE) return 0;
    if (CryptAcquireContextW(&p, NULL, NULL, PROV_RSA_FULL, CRYPT_VERIFYCONTEXT) && CryptCreateHash(p, CALG_MD5, 0, 0, &h)) {
        while (ReadFile(f, b, sizeof b, &n, NULL) && n) CryptHashData(h, b, n, 0);
        if (CryptGetHashParam(h, HP_HASHVAL, d, &k, 0))
            for (i = 0; i < 16; i++) sprintf(hex + 2 * i, "%02x", d[i]);
    }
    if (h) CryptDestroyHash(h);
    if (p) CryptReleaseContext(p, 0);
    CloseHandle(f);
    return !strcmp(hex, want);
}

#ifndef HOST
#define HOST L"https://www.python.org/ftp/python"
#define MD5_NEW "5eddb0b6f12c852725de071ae681dde4"
#endif
static int install_python(int old) {
    const WCHAR *v = old ? L"3.8.10" : L"3.12.10";
    WCHAR url[256], file[MAX_PATH + 64], dir[MAX_PATH], cmd[1024];
    int r;
    _snwprintf(url, 255, HOST L"/%s/python-%s-amd64.exe", v, v);
    GetTempPathW(MAX_PATH, dir);
    _snwprintf(file, MAX_PATH + 63, L"%srm501-python-%s.exe", dir, v);
    say(T("      正在下載 Python %s (約 26 MB)，請稍等…\n", "      Downloading Python %s (about 26 MB), please wait...\n"), v);
    if (URLDownloadToFileW(NULL, url, file, 0, NULL) != S_OK) {
        say(T("      下載失敗，請檢查網路。\n", "      Download failed. Check the network.\n"));
        return 0;
    }
    if (!signed_by_python(file) && !same_md5(file, old ? "62cf1a12a5276b0259e8761d4cf4fe42" : MD5_NEW)) {
        say(T("      下載的檔案和 Python 官方的不一樣，為了安全不執行。\n", "      The downloaded file does not match the official Python installer. Not run, for safety.\n"));
        DeleteFileW(file);
        return 0;
    }
    say(T("      正在安裝 Python…\n", "      Installing Python...\n"));
    _snwprintf(cmd, 1023, L"\"%s\" /passive InstallAllUsers=0 PrependPath=1 Include_test=0", file);
    r = run(cmd, NULL, 0, INFINITE);
    DeleteFileW(file);
    return (r == 0 || r == 3010) && find_python();
}

static int imports(const WCHAR *mod) {
    WCHAR cmd[2048];
    char out[256];
    _snwprintf(cmd, 2047, L"\"%s\" -c \"import %s\"", py, mod);
    return run(cmd, out, sizeof out, 120000) == 0;
}

static int package(const WCHAR *mod, const WCHAR *pip, const WCHAR *what) {
    WCHAR cmd[2048];
    if (imports(mod)) {
        say(T("  [OK] %s (%s) 已經有了\n", "  [OK] %s (%s) already installed\n"), pip, what);
        return 1;
    }
    say(T("  正在安裝 %s (%s)…\n", "  Installing %s (%s)...\n"), pip, what);
    _snwprintf(cmd, 2047, L"\"%s\" -m pip install --disable-pip-version-check %s", py, pip);
    if (run(cmd, NULL, 0, INFINITE) == 0 && imports(mod)) {
        say(L"  [OK] %s\n", pip);
        return 1;
    }
    say(T("  [X]  %s 安裝失敗\n", "  [X]  %s failed to install\n"), pip);
    return 0;
}

static int has_dir(const WCHAR *pattern) {
    WCHAR e[MAX_PATH];
    WIN32_FIND_DATAW d;
    HANDLE h;
    ExpandEnvironmentStringsW(pattern, e, MAX_PATH);
    h = FindFirstFileW(e, &d);
    if (h == INVALID_HANDLE_VALUE) return 0;
    FindClose(h);
    return 1;
}

static int finish(int code) {
    WCHAR b[8];
    DWORD n;
    if (waitkey) {
        say(T("\n按 Enter 關閉。", "\nPress Enter to close."));
        ReadConsoleW(GetStdHandle(STD_INPUT_HANDLE), b, 4, &n, NULL);
    }
    return code;
}

int wmain(int argc, WCHAR **argv) {
    OSVERSIONINFOEXW v = {sizeof v};
    LONG(WINAPI * ver)(void *) = (void *)GetProcAddress(GetModuleHandleW(L"ntdll.dll"), "RtlGetVersion");
    HMODULE ni;
    int i, ok, nidll, pylon, win11;
    zh = PRIMARYLANGID(GetUserDefaultUILanguage()) == LANG_CHINESE;
    for (i = 1; i < argc; i++) {
        if (!wcscmp(argv[i], L"--en")) zh = 0;
        if (!wcscmp(argv[i], L"--zh")) zh = 1;
        if (!wcscmp(argv[i], L"--no-wait")) waitkey = 0;
    }
    SetConsoleTitleW(T("RM-501 一鍵安裝", "RM-501 setup"));
    if (ver) ver(&v);
    win11 = v.dwMajorVersion == 10 && v.dwBuildNumber >= 22000;
    say(T("RM-501 一鍵安裝　(不會動到手臂，也不會改 LabVIEW 和 NI 驅動)\n\n", "RM-501 setup  (does not touch the arm, LabVIEW or the NI driver)\n\n"));

    say(L"[1/3] Python\n");
    if (!find_python() && !install_python(v.dwMajorVersion < 10)) {
        say(T("  [X]  Python 沒有裝好。請自己到這裡下載，安裝時勾選 Add Python to PATH，再執行一次：\n       https://www.python.org/downloads/windows/\n",
              "  [X]  Python was not installed. Download it here, tick Add Python to PATH, then run this again:\n       https://www.python.org/downloads/windows/\n"));
        return finish(1);
    }
    say(L"  [OK] %s\n\n", py);

    say(T("[2/3] Python 套件\n", "[2/3] Python packages\n"));
    ok = package(L"nifpga", L"nifpga", T("連接 cRIO", "cRIO connection"));
    ok &= package(L"numpy", L"numpy", T("影像計算", "image math"));
    ok &= package(L"pypylon.pylon", L"pypylon", T("Basler 相機", "Basler cameras"));
    ok &= package(L"cv2.aruco", L"opencv-python", T("鏡頭校正", "lens calibration"));

    say(T("\n[3/3] 驅動程式 (只檢查，不安裝)\n", "\n[3/3] Drivers (checked only, not installed)\n"));
    ni = LoadLibraryW(L"NiFpga.dll");
    nidll = ni != NULL;
    if (ni) FreeLibrary(ni);
    if (nidll) say(T("  [OK] NI 驅動 (NiFpga.dll)\n", "  [OK] NI driver (NiFpga.dll)\n"));
    else {
        say(T("  [X]  沒有 NI 驅動，還不能接真的手臂。只用模擬不需要它。\n", "  [X]  No NI driver, so the real arm cannot be connected. Simulation does not need it.\n"));
        if (win11) say(T("       這台是 Windows 11，NI 沒有支援 cRIO-9014 又能用在 Windows 11 的版本。\n       請改用原本能用 LabVIEW 控制手臂的那台電腦。\n",
                         "       This is Windows 11. NI has no version that supports both the cRIO-9014 and Windows 11.\n       Use the PC that already controls the arm with LabVIEW.\n"));
        else say(T("       如果這台原本就能用 LabVIEW 控制手臂，先不要重裝，把這個畫面拍給 Claude 看。\n",
                   "       If this PC already controls the arm with LabVIEW, do not reinstall. Send a photo of this window to Claude.\n"));
    }
    pylon = has_dir(L"%ProgramW6432%\\Basler\\pylon*");
    if (pylon) say(T("  [OK] Basler pylon\n", "  [OK] Basler pylon\n"));
    else {
        say(T("  [!]  沒有 Basler pylon，手上的 USB 相機需要它的驅動。正在開啟下載頁，選 Windows 版，安裝時要勾 USB 和 GigE。\n       不用相機可以略過。\n",
              "  [!]  Basler pylon not found; the USB hand camera needs its driver. Opening the download page: choose Windows, and tick USB and GigE.\n       Skip it if you do not use the cameras.\n"));
        if (waitkey) ShellExecuteW(NULL, L"open", L"https://www.baslerweb.com/en-us/software/pylon/", NULL, NULL, SW_SHOWNORMAL);
    }
    say(ok ? T("\n完成。現在可以執行 2_control_panel.py\n", "\nDone. You can now run 2_control_panel.py\n")
           : T("\n有套件沒裝好。請檢查網路，再執行一次，已經裝好的會自動略過。\n", "\nSome packages failed. Check the network and run this again; finished ones are skipped.\n"));
    return finish(ok ? 0 : 1);
}
