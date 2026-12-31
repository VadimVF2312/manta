// Game launcher for the PC build: lists recent games and anything in a "games"
// folder next to the executable, and offers ISO / extracted-folder pickers.
#include "launcher.h"

#if defined(_WIN32)

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <commdlg.h>
#include <shlobj.h>
#include <shellapi.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace manta_pc {

namespace {

std::wstring widen(const std::string& s, UINT cp = CP_UTF8) {
    if (s.empty()) return std::wstring();
    const int n = MultiByteToWideChar(cp, 0, s.data(), (int)s.size(), nullptr, 0);
    std::wstring out((size_t)n, L'\0');
    if (n > 0) MultiByteToWideChar(cp, 0, s.data(), (int)s.size(), out.data(), n);
    return out;
}

std::string narrow(const std::wstring& s, UINT cp = CP_ACP) {
    if (s.empty()) return std::string();
    const int n = WideCharToMultiByte(cp, 0, s.data(), (int)s.size(), nullptr, 0, nullptr, nullptr);
    std::string out((size_t)n, '\0');
    if (n > 0) WideCharToMultiByte(cp, 0, s.data(), (int)s.size(), out.data(), n, nullptr, nullptr);
    return out;
}

std::wstring lower(std::wstring s) {
    for (wchar_t& c : s)
        if (c >= L'A' && c <= L'Z') c = (wchar_t)(c - L'A' + L'a');
    return s;
}

bool file_exists(const std::wstring& path) {
    const DWORD a = GetFileAttributesW(path.c_str());
    return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY);
}

bool dir_exists(const std::wstring& path) {
    const DWORD a = GetFileAttributesW(path.c_str());
    return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY);
}

bool is_image_file(const std::wstring& path) {
    const size_t dot = path.find_last_of(L'.');
    const size_t slash = path.find_last_of(L"\\/");
    if (dot == std::wstring::npos || (slash != std::wstring::npos && dot < slash)) return false;
    const std::wstring ext = lower(path.substr(dot));
    return ext == L".iso" || ext == L".img" || ext == L".bin";
}

bool is_disc_dir(const std::wstring& path) {
    return dir_exists(path) && file_exists(path + L"\\SYSTEM.CNF");
}

std::wstring exe_directory() {
    wchar_t buf[32768];
    const DWORD n = GetModuleFileNameW(nullptr, buf, (DWORD)std::size(buf));
    std::wstring path(buf, n);
    const size_t slash = path.find_last_of(L"\\/");
    return slash == std::wstring::npos ? std::wstring() : path.substr(0, slash + 1);
}

struct Entry {
    std::wstring label;
    std::wstring path;
    bool is_dir = false;
};

constexpr int kIdList = 1001;
constexpr int kIdRun = 1002;
constexpr int kIdPickIso = 1003;
constexpr int kIdPickDir = 1004;
constexpr int kIdCancel = 1005;

class Launcher {
public:
    std::string run() {
        OleInitialize(nullptr);
        load_entries();

        SetProcessDPIAware();
        WNDCLASSEXW wc = {};
        wc.cbSize = sizeof(wc);
        wc.style = CS_HREDRAW | CS_VREDRAW;
        wc.lpfnWndProc = &Launcher::proc;
        wc.hInstance = GetModuleHandleW(nullptr);
        wc.lpszClassName = L"MantaLauncher";
        wc.hCursor = LoadCursorW(nullptr, (LPCWSTR)IDC_ARROW);
        wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1);
        RegisterClassExW(&wc);

        RECT r = {0, 0, 700, 460};
        const DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
        AdjustWindowRectEx(&r, style, FALSE, 0);
        const int w = r.right - r.left, h = r.bottom - r.top;
        const int sx = GetSystemMetrics(SM_CXSCREEN), sy = GetSystemMetrics(SM_CYSCREEN);
        hwnd = CreateWindowExW(0, L"MantaLauncher", L"Manta — выбор игры", style,
                               std::max(0, (sx - w) / 2), std::max(0, (sy - h) / 2), w, h,
                               nullptr, nullptr, wc.hInstance, this);
        if (!hwnd) {
            OleUninitialize();
            return std::string();
        }

        ShowWindow(hwnd, SW_SHOW);
        UpdateWindow(hwnd);
        SetForegroundWindow(hwnd);

        MSG msg;
        while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (font) DeleteObject(font);
        if (brush) DeleteObject(brush);
        OleUninitialize();
        return chosen.empty() ? std::string() : narrow(chosen);
    }

private:
    HWND hwnd = nullptr, list = nullptr, status = nullptr;
    HWND run_btn = nullptr, iso_btn = nullptr, dir_btn = nullptr, cancel_btn = nullptr;
    HFONT font = nullptr;
    HBRUSH brush = nullptr;
    std::wstring exe_dir, recent_file;
    std::vector<Entry> entries;
    std::wstring chosen;
    bool done = false;

    static LRESULT CALLBACK proc(HWND h, UINT msg, WPARAM wp, LPARAM lp) {
        if (msg == WM_NCCREATE)
            SetWindowLongPtrW(h, GWLP_USERDATA, (LONG_PTR)((CREATESTRUCTW*)lp)->lpCreateParams);
        Launcher* self = (Launcher*)GetWindowLongPtrW(h, GWLP_USERDATA);
        if (!self) return DefWindowProcW(h, msg, wp, lp);
        switch (msg) {
            case WM_CREATE: self->hwnd = h; self->create_controls(); return 0;
            case WM_COMMAND: self->on_command(LOWORD(wp), HIWORD(wp)); return 0;
            case WM_DROPFILES: self->on_drop((HDROP)wp); return 0;
            case WM_CLOSE: DestroyWindow(h); return 0;
            case WM_DESTROY: PostQuitMessage(0); return 0;
            default: return DefWindowProcW(h, msg, wp, lp);
        }
    }

    HWND control(const wchar_t* cls, const wchar_t* text, DWORD style, DWORD exstyle, int x, int y, int w, int h, int id) {
        HWND c = CreateWindowExW(exstyle, cls, text, WS_CHILD | WS_VISIBLE | style, x, y, w, h, hwnd,
                                 (HMENU)(INT_PTR)id, GetModuleHandleW(nullptr), nullptr);
        if (c && font) SendMessageW(c, WM_SETFONT, (WPARAM)font, TRUE);
        return c;
    }

    void create_controls() {
        NONCLIENTMETRICSW ncm = {};
        ncm.cbSize = sizeof(ncm);
        if (SystemParametersInfoW(SPI_GETNONCLIENTMETRICS, sizeof(ncm), &ncm, 0))
            font = CreateFontIndirectW(&ncm.lfMessageFont);
        brush = CreateSolidBrush(RGB(255, 255, 255));

        control(L"STATIC", L"Выберите игру из списка или откройте образ / папку с распакованным диском:",
                SS_LEFT, 0, 14, 14, 670, 20, 0);
        list = control(L"LISTBOX", nullptr, WS_BORDER | WS_VSCROLL | WS_HSCROLL | WS_TABSTOP | LBS_NOTIFY | LBS_NOINTEGRALHEIGHT,
                       WS_EX_CLIENTEDGE, 14, 42, 670, 330, kIdList);
        SendMessageW(list, LB_SETHORIZONTALEXTENT, 1500, 0);
        status = control(L"STATIC", L"", SS_LEFT | SS_PATHELLIPSIS, 0, 14, 378, 440, 20, 0);
        run_btn = control(L"BUTTON", L"Запустить", BS_DEFPUSHBUTTON | WS_TABSTOP, 0, 14, 410, 130, 32, kIdRun);
        iso_btn = control(L"BUTTON", L"Открыть ISO…", BS_PUSHBUTTON | WS_TABSTOP, 0, 156, 410, 150, 32, kIdPickIso);
        dir_btn = control(L"BUTTON", L"Открыть папку…", BS_PUSHBUTTON | WS_TABSTOP, 0, 318, 410, 160, 32, kIdPickDir);
        cancel_btn = control(L"BUTTON", L"Выход", BS_PUSHBUTTON | WS_TABSTOP, 0, 540, 410, 144, 32, kIdCancel);

        for (const Entry& e : entries) {
            const LRESULT idx = SendMessageW(list, LB_ADDSTRING, 0, (LPARAM)e.label.c_str());
            if (idx >= 0) SendMessageW(list, LB_SETITEMDATA, (WPARAM)idx, (LPARAM)(INT_PTR)(&e - entries.data()));
        }
        if (!entries.empty()) SendMessageW(list, LB_SETCURSEL, 0, 0);
        EnableWindow(run_btn, !entries.empty());
        update_status();
        DragAcceptFiles(hwnd, TRUE);
        SetFocus(list);
    }

    void update_status() {
        const LRESULT sel = SendMessageW(list, LB_GETCURSEL, 0, 0);
        if (sel < 0 || (size_t)sel >= entries.size()) {
            SetWindowTextW(status, entries.empty()
                ? L"Список пуст — откройте ISO или папку с SYSTEM.CNF."
                : L"Выберите строку и нажмите «Запустить» или дважды щёлкните по ней.");
            return;
        }
        SetWindowTextW(status, entries[(size_t)sel].path.c_str());
    }

    void add_entry(const std::wstring& path, bool is_dir) {
        const std::wstring key = lower(path);
        for (const Entry& e : entries)
            if (lower(e.path) == key) return;
        Entry e;
        e.path = path;
        e.is_dir = is_dir;
        e.label = std::wstring(is_dir ? L"[Папка]  " : L"[ISO]    ") + path;
        entries.push_back(std::move(e));
    }

    void scan_dir(const std::wstring& dir, bool scan_images, bool scan_subdirs) {
        WIN32_FIND_DATAW fd;
        HANDLE h = FindFirstFileW((dir + L"\\*").c_str(), &fd);
        if (h == INVALID_HANDLE_VALUE) return;
        std::vector<std::wstring> subdirs;
        do {
            if (wcscmp(fd.cFileName, L".") == 0 || wcscmp(fd.cFileName, L"..") == 0) continue;
            const std::wstring path = dir + L"\\" + fd.cFileName;
            if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
                if (is_disc_dir(path)) add_entry(path, true);
                else if (scan_subdirs) subdirs.push_back(path);
            } else if (scan_images && is_image_file(path)) {
                add_entry(path, false);
            }
        } while (FindNextFileW(h, &fd));
        FindClose(h);
    }

    void load_entries() {
        exe_dir = exe_directory();
        if (exe_dir.empty()) return;
        recent_file = exe_dir + L"manta_recent.txt";

        // Recently launched games first.
        FILE* fp = nullptr;
        if (_wfopen_s(&fp, recent_file.c_str(), L"rb") == 0 && fp) {
            std::string text;
            char buf[4096];
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), fp)) > 0) text.append(buf, n);
            fclose(fp);
            size_t pos = 0;
            while (pos < text.size()) {
                size_t nl = text.find('\n', pos);
                if (nl == std::string::npos) nl = text.size();
                std::string line = text.substr(pos, nl - pos);
                if (!line.empty() && line.back() == '\r') line.pop_back();
                pos = nl + 1;
                if (line.empty()) continue;
                const std::wstring path = widen(line);
                if (is_disc_dir(path)) add_entry(path, true);
                else if (is_image_file(path) && file_exists(path)) add_entry(path, false);
            }
        }

        // Games stored next to the executable.
        scan_dir(exe_dir, true, false);
        const std::wstring games = exe_dir + L"games";
        if (dir_exists(games)) scan_dir(games, true, true);
    }

    void remember(const std::wstring& path) {
        std::vector<std::wstring> list_lines;
        FILE* fp = nullptr;
        if (_wfopen_s(&fp, recent_file.c_str(), L"rb") == 0 && fp) {
            std::string text;
            char buf[4096];
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), fp)) > 0) text.append(buf, n);
            fclose(fp);
            size_t pos = 0;
            while (pos < text.size()) {
                size_t nl = text.find('\n', pos);
                if (nl == std::string::npos) nl = text.size();
                std::string line = text.substr(pos, nl - pos);
                if (!line.empty() && line.back() == '\r') line.pop_back();
                pos = nl + 1;
                if (!line.empty()) list_lines.push_back(widen(line));
            }
        }
        const std::wstring key = lower(path);
        list_lines.erase(std::remove_if(list_lines.begin(), list_lines.end(),
                                        [&](const std::wstring& s) { return lower(s) == key; }),
                         list_lines.end());
        list_lines.insert(list_lines.begin(), path);
        if (list_lines.size() > 12) list_lines.resize(12);

        if (_wfopen_s(&fp, recent_file.c_str(), L"wb") == 0 && fp) {
            for (const std::wstring& s : list_lines) {
                const std::string line = narrow(s, CP_UTF8) + "\n";
                fwrite(line.data(), 1, line.size(), fp);
            }
            fclose(fp);
        }
    }

    void finish(const std::wstring& path) {
        chosen = path;
        remember(path);
        DestroyWindow(hwnd);
    }

    void run_selected() {
        const LRESULT sel = SendMessageW(list, LB_GETCURSEL, 0, 0);
        if (sel < 0 || (size_t)sel >= entries.size()) return;
        finish(entries[(size_t)sel].path);
    }

    void pick_iso() {
        wchar_t file[4096] = {};
        OPENFILENAMEW ofn = {};
        ofn.lStructSize = sizeof(ofn);
        ofn.hwndOwner = hwnd;
        ofn.lpstrFilter = L"Образы PS2 (*.iso;*.img;*.bin)\0*.iso;*.img;*.bin\0Все файлы (*.*)\0*.*\0";
        ofn.lpstrFile = file;
        ofn.nMaxFile = (DWORD)std::size(file);
        ofn.lpstrTitle = L"Выберите образ диска PS2";
        ofn.Flags = OFN_EXPLORER | OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
        if (GetOpenFileNameW(&ofn)) finish(file);
    }

    void pick_dir() {
        BROWSEINFOW bi = {};
        bi.hwndOwner = hwnd;
        bi.lpszTitle = L"Выберите папку с распакованным образом (SYSTEM.CNF)";
        bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
        PIDLIST_ABSOLUTE pidl = SHBrowseForFolderW(&bi);
        if (!pidl) return;
        wchar_t path[4096] = {};
        const bool ok = SHGetPathFromIDListW(pidl, path) != FALSE;
        CoTaskMemFree(pidl);
        if (!ok) return;
        if (!is_disc_dir(path)) {
            MessageBoxW(hwnd, L"В выбранной папке нет файла SYSTEM.CNF.\n"
                              L"Выберите папку с распакованным диском PS2 или откройте ISO.",
                        L"Manta", MB_OK | MB_ICONWARNING);
            return;
        }
        finish(path);
    }

    void on_command(int id, int code) {
        switch (id) {
            case kIdList:
                if (code == LBN_SELCHANGE) {
                    EnableWindow(run_btn, SendMessageW(list, LB_GETCURSEL, 0, 0) >= 0);
                    update_status();
                } else if (code == LBN_DBLCLK) {
                    run_selected();
                }
                break;
            case kIdRun: run_selected(); break;
            case kIdPickIso: pick_iso(); break;
            case kIdPickDir: pick_dir(); break;
            case kIdCancel:
            case IDCANCEL: DestroyWindow(hwnd); break;
            default: break;
        }
    }

    void on_drop(HDROP drop) {
        wchar_t path[4096] = {};
        if (DragQueryFileW(drop, 0, path, (UINT)std::size(path))) {
            DragQueryFileW(drop, 0xFFFFFFFF, nullptr, 0);
            if (is_disc_dir(path)) {
                DragFinish(drop);
                finish(path);
                return;
            }
            if (is_image_file(path) && file_exists(path)) {
                DragFinish(drop);
                finish(path);
                return;
            }
            MessageBoxW(hwnd, L"Перетащите на окно ISO-образ PS2 или папку с SYSTEM.CNF.", L"Manta",
                        MB_OK | MB_ICONWARNING);
        }
        DragFinish(drop);
    }
};

}  // namespace

std::string pick_game_launcher() {
    Launcher l;
    return l.run();
}

void show_error(const std::string& message) {
    const std::wstring w = widen(message, CP_UTF8);
    MessageBoxW(nullptr, w.c_str(), L"Manta", MB_OK | MB_ICONERROR | MB_SETFOREGROUND);
}

std::string exe_dir() {
    wchar_t buf[32768];
    const DWORD n = GetModuleFileNameW(nullptr, buf, (DWORD)std::size(buf));
    if (n == 0) return std::string();
    std::wstring path(buf, n);
    const size_t slash = path.find_last_of(L"\\/");
    if (slash == std::wstring::npos) return std::string();
    return narrow(path.substr(0, slash + 1));
}

}  // namespace manta_pc

#else

#include <cstdio>

namespace manta_pc {

std::string pick_game_launcher() { return std::string(); }

void show_error(const std::string& message) { std::fprintf(stderr, "manta: %s\n", message.c_str()); }

std::string exe_dir() { return std::string(); }

}  // namespace manta_pc

#endif
