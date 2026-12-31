// Win32 game window: presentation, keyboard input and the settings menu.
//
// Every change made through the menu applies immediately and is written to the settings file.
#include "window.h"
#include "gamepad.h"
#include "gl_renderer.h"

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <thread>
#include <vector>

namespace {

using namespace frontend;
using Clock = std::chrono::steady_clock;

constexpr const char* kClass = "MantaWindowClass";
constexpr DWORD kWindowed = WS_OVERLAPPEDWINDOW;

enum Command : UINT {
    kCmdResolution = 100, kCmdAspect = 200, kCmdFilter = 210,
    kCmdFullscreen = 220, kCmdFrameLimit, kCmdShowFps, kCmdSkipMovies, kCmdScreenshot, kCmdExit,
    kCmdRenderer = 230, kCmdKey = 300, kCmdResetKeys = 390, kCmdPadStatus = 391,
};

void put32(u8* p, u32 v) { std::memcpy(p, &v, 4); }
void put16(u8* p, u16 v) { std::memcpy(p, &v, 2); }

// Saves the presented 0x00RRGGBB picture as an uncompressed 24-bit BMP.
bool write_screenshot_bmp(const std::string& path, const std::vector<u32>& px, int w, int h) {
    if (w <= 0 || h <= 0 || px.size() < (size_t)w * (size_t)h) return false;
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    const u32 row = ((u32)w * 3u + 3u) & ~3u;
    const u32 data_size = row * (u32)h;
    u8 hdr[54] = {};
    hdr[0] = 'B';
    hdr[1] = 'M';
    put32(hdr + 2, 54 + data_size);
    put32(hdr + 10, 54);
    put32(hdr + 14, 40);
    put32(hdr + 18, (u32)w);
    put32(hdr + 22, (u32)h);
    put16(hdr + 26, 1);
    put16(hdr + 28, 24);
    put32(hdr + 34, data_size);
    f.write((const char*)hdr, 54);
    std::vector<u8> line(row);
    for (int y = h - 1; y >= 0; y--) {
        std::fill(line.begin(), line.end(), 0);
        for (int x = 0; x < w; x++) {
            const u32 c = px[(size_t)y * (size_t)w + (size_t)x];
            line[(size_t)x * 3 + 0] = (u8)(c & 0xFF);
            line[(size_t)x * 3 + 1] = (u8)((c >> 8) & 0xFF);
            line[(size_t)x * 3 + 2] = (u8)((c >> 16) & 0xFF);
        }
        f.write((const char*)line.data(), (std::streamsize)row);
    }
    return (bool)f;
}

class Window {
public:
    Window(System& s, const WindowOptions& o) : sys(s), options(o) {}

    bool open() {
        settings.load(options.config);
        client_w = options.scale > 0 ? 640 * options.scale : settings.width;
        client_h = options.scale > 0 ? 480 * options.scale : settings.height;

        // Real pixels instead of a picture stretched by the desktop scale factor.
        SetProcessDPIAware();
        WNDCLASSA wc = {};
        wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
        wc.lpfnWndProc = proc;
        wc.hInstance = GetModuleHandleA(nullptr);
        wc.lpszClassName = kClass;
        wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
        RegisterClassA(&wc);
        hwnd = CreateWindowA(kClass, "Manta", kWindowed, CW_USEDEFAULT, CW_USEDEFAULT, 640, 480, nullptr, nullptr,
                             wc.hInstance, this);
        if (!hwnd) return false;
        build_menu();
        resize_client();
        const int want_renderer = options.renderer >= 0 ? options.renderer : settings.renderer;
        apply_renderer(want_renderer, false);
        if (want_renderer == kRendererOpenGL && active_renderer != kRendererOpenGL)
            std::fprintf(stderr, "manta: OpenGL unavailable (%s); using software renderer\n", gl.error().c_str());
        else
            std::fprintf(stderr, "manta: renderer: %s\n", active_renderer == kRendererOpenGL ? "OpenGL" : "software");
        refresh_menu();
        if (options.fullscreen || settings.fullscreen) set_fullscreen(true);
        ShowWindow(hwnd, SW_SHOW);
        return true;
    }

    void run() {
        const u64 start = sys.gs.frame_count;
        u64 last = start;
        while (running && !sys.exit_requested && !sys.halt_cpu) {
            MSG msg;
            while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
                TranslateMessage(&msg);
                DispatchMessageA(&msg);
            }
            if (!running) break;
            update_pad();
            sys.run_slice();
            if (sys.gs.frame_count == last) continue;
            last = sys.gs.frame_count;
            sys.gs_present();
            InvalidateRect(hwnd, nullptr, FALSE);
            UpdateWindow(hwnd);
            count_frame();
            if (options.frames && last - start >= options.frames) break;
            if (settings.frame_limit) pace();
        }
        gl.shutdown();
        if (hwnd) DestroyWindow(hwnd);
    }

private:
    System& sys;
    const WindowOptions& options;
    Settings settings;
    HWND hwnd = nullptr;
    HMENU menu = nullptr, res_menu = nullptr, aspect_menu = nullptr, filter_menu = nullptr, renderer_menu = nullptr,
          video_menu = nullptr, key_menu = nullptr;
    bool running = true, fullscreen = false;
    int client_w = 960, client_h = 720;
    int active_renderer = kRendererSoftware;
    int capture = -1;            // input waiting for a new key, or -1
    WINDOWPLACEMENT placement{};  // windowed position while in full screen
    Scaler scaler;
    GlRenderer gl;
    std::vector<u32> back;
    Gamepad gamepad;
    bool pad_connected = false;
    std::string pad_name;
    Clock::time_point next_frame{}, fps_start = Clock::now();
    int fps_frames = 0, fps = 0;

    void save() {
        if (!settings.save(options.config))
            std::fprintf(stderr, "manta: cannot write settings to %s\n", options.config.c_str());
    }

    // ---- menu ----
    std::string key_label(int input) const {
        const UINT vk = (UINT)settings.keys[input];
        LONG code = (LONG)(MapVirtualKeyA(vk, MAPVK_VK_TO_VSC) << 16);
        if ((vk >= VK_PRIOR && vk <= VK_DOWN) || vk == VK_INSERT || vk == VK_DELETE || vk == VK_DIVIDE) code |= 1 << 24;
        char name[64] = "";
        if (!GetKeyNameTextA(code, name, sizeof(name))) std::snprintf(name, sizeof(name), "0x%02X", vk);
        return std::string(kInputNames[input]) + "\t" + name;
    }

    void build_menu() {
        menu = CreateMenu();
        video_menu = CreatePopupMenu();
        res_menu = CreatePopupMenu();
        aspect_menu = CreatePopupMenu();
        filter_menu = CreatePopupMenu();
        renderer_menu = CreatePopupMenu();
        key_menu = CreatePopupMenu();
        for (size_t i = 0; i < std::size(kResolutions); i++) {
            const std::string s = std::to_string(kResolutions[i].w) + " x " + std::to_string(kResolutions[i].h);
            AppendMenuA(res_menu, MF_STRING, kCmdResolution + i, s.c_str());
        }
        for (UINT i = 0; i < kAspectCount; i++) AppendMenuA(aspect_menu, MF_STRING, kCmdAspect + i, kAspectNames[i]);
        for (UINT i = 0; i < kFilterCount; i++) AppendMenuA(filter_menu, MF_STRING, kCmdFilter + i, kFilterNames[i]);
        for (UINT i = 0; i < kRendererCount; i++)
            AppendMenuA(renderer_menu, MF_STRING, kCmdRenderer + i, kRendererNames[i]);
        AppendMenuA(video_menu, MF_POPUP, (UINT_PTR)res_menu, "Window &resolution");
        AppendMenuA(video_menu, MF_POPUP, (UINT_PTR)aspect_menu, "&Aspect ratio");
        AppendMenuA(video_menu, MF_POPUP, (UINT_PTR)filter_menu, "&Scaling");
        AppendMenuA(video_menu, MF_POPUP, (UINT_PTR)renderer_menu, "&Renderer");
        AppendMenuA(video_menu, MF_SEPARATOR, 0, nullptr);
        AppendMenuA(video_menu, MF_STRING, kCmdFullscreen, "&Full screen\tF11");
        AppendMenuA(video_menu, MF_STRING, kCmdFrameLimit, "&Limit to 60 fps");
        AppendMenuA(video_menu, MF_STRING, kCmdShowFps, "Show f&ps");
        AppendMenuA(video_menu, MF_STRING, kCmdSkipMovies, "S&kip movies (auto Start)");
        AppendMenuA(video_menu, MF_SEPARATOR, 0, nullptr);
        AppendMenuA(video_menu, MF_STRING, kCmdScreenshot, "Save &screenshot\tF12");
        AppendMenuA(video_menu, MF_STRING, kCmdExit, "E&xit\tEsc");
        for (int i = 0; i < kInputCount; i++) AppendMenuA(key_menu, MF_STRING, kCmdKey + i, "");
        AppendMenuA(key_menu, MF_SEPARATOR, 0, nullptr);
        AppendMenuA(key_menu, MF_STRING | MF_GRAYED, kCmdPadStatus, "Gamepad: not detected");
        AppendMenuA(key_menu, MF_STRING, kCmdResetKeys, "Restore &defaults");
        AppendMenuA(menu, MF_POPUP, (UINT_PTR)video_menu, "&Video");
        AppendMenuA(menu, MF_POPUP, (UINT_PTR)key_menu, "&Controls");
        SetMenu(hwnd, menu);
        refresh_menu();
    }

    void refresh_menu() {
        for (size_t i = 0; i < std::size(kResolutions); i++)
            CheckMenuItem(res_menu, (UINT)(kCmdResolution + i),
                          kResolutions[i].w == client_w && kResolutions[i].h == client_h ? MF_CHECKED : MF_UNCHECKED);
        CheckMenuRadioItem(aspect_menu, kCmdAspect, kCmdAspect + kAspectCount - 1, kCmdAspect + settings.aspect, MF_BYCOMMAND);
        CheckMenuRadioItem(filter_menu, kCmdFilter, kCmdFilter + kFilterCount - 1, kCmdFilter + settings.filter, MF_BYCOMMAND);
        CheckMenuRadioItem(renderer_menu, kCmdRenderer, kCmdRenderer + kRendererCount - 1,
                           kCmdRenderer + active_renderer, MF_BYCOMMAND);
        CheckMenuItem(video_menu, kCmdFullscreen, fullscreen ? MF_CHECKED : MF_UNCHECKED);
        CheckMenuItem(video_menu, kCmdFrameLimit, settings.frame_limit ? MF_CHECKED : MF_UNCHECKED);
        CheckMenuItem(video_menu, kCmdShowFps, settings.show_fps ? MF_CHECKED : MF_UNCHECKED);
        CheckMenuItem(video_menu, kCmdSkipMovies, settings.skip_movies ? MF_CHECKED : MF_UNCHECKED);
        for (int i = 0; i < kInputCount; i++)
            ModifyMenuA(key_menu, kCmdKey + i, MF_BYCOMMAND | MF_STRING, kCmdKey + i, key_label(i).c_str());
        update_gamepad_menu();
    }

    void update_gamepad_menu() {
        std::string label = "Gamepad: ";
        if (pad_connected) label += pad_name.empty() ? "connected" : pad_name;
        else label += "not detected";
        ModifyMenuA(key_menu, kCmdPadStatus, MF_BYCOMMAND | MF_STRING | MF_GRAYED, kCmdPadStatus, label.c_str());
    }

    void command(UINT id) {
        capture = -1;
        if (id >= kCmdResolution && id < kCmdResolution + std::size(kResolutions)) {
            client_w = settings.width = kResolutions[id - kCmdResolution].w;
            client_h = settings.height = kResolutions[id - kCmdResolution].h;
            if (fullscreen) set_fullscreen(false);
            settings.fullscreen = false;
            ShowWindow(hwnd, SW_RESTORE);
            resize_client();
        } else if (id >= kCmdAspect && id < kCmdAspect + kAspectCount) {
            settings.aspect = (int)(id - kCmdAspect);
        } else if (id >= kCmdFilter && id < kCmdFilter + kFilterCount) {
            settings.filter = (int)(id - kCmdFilter);
        } else if (id >= kCmdRenderer && id < kCmdRenderer + kRendererCount) {
            apply_renderer((int)(id - kCmdRenderer), true);
            settings.renderer = active_renderer;
        } else if (id >= kCmdKey && id < kCmdKey + kInputCount) {
            capture = (int)(id - kCmdKey);
            update_title();
            return;
        } else {
            switch (id) {
                case kCmdFullscreen:
                    set_fullscreen(!fullscreen);
                    settings.fullscreen = fullscreen;
                    break;
                case kCmdFrameLimit: settings.frame_limit = !settings.frame_limit; next_frame = {}; break;
                case kCmdShowFps: settings.show_fps = !settings.show_fps; break;
                case kCmdSkipMovies: settings.skip_movies = !settings.skip_movies; break;
                case kCmdScreenshot: save_screenshot(); return;
                case kCmdResetKeys: settings.reset_keys(); break;
                case kCmdExit: close(); return;
                default: return;
            }
        }
        save();
        refresh_menu();
        update_title();
        InvalidateRect(hwnd, nullptr, FALSE);
    }

    void update_title() {
        std::string t = "Manta";
        if (capture >= 0) t += std::string(" - press a key for ") + kInputNames[capture] + " (Esc: cancel)";
        else if (settings.show_fps) t += " - " + std::to_string(fps) + " fps (" + std::to_string(fps * 100 / 60) + "%)";
        SetWindowTextA(hwnd, t.c_str());
    }

    void apply_renderer(int want, bool report) {
        if (want == kRendererOpenGL) {
            if (gl.ready() || gl.init(hwnd)) {
                active_renderer = kRendererOpenGL;
                return;
            }
            const std::string why = gl.error();
            gl.shutdown();
            active_renderer = kRendererSoftware;
            if (report)
                MessageBoxA(hwnd, ("OpenGL is not available; using the software renderer.\n" + why).c_str(), "Manta",
                            MB_OK | MB_ICONWARNING);
            return;
        }
        gl.shutdown();
        active_renderer = kRendererSoftware;
    }

    void save_screenshot() {
        const size_t slash = options.config.find_last_of("/\\");
        const std::string dir = (slash == std::string::npos ? std::string() : options.config.substr(0, slash + 1)) + "screenshots";
        CreateDirectoryA(dir.c_str(), nullptr);
        SYSTEMTIME st;
        GetLocalTime(&st);
        char name[128];
        std::snprintf(name, sizeof(name), "\\manta_%04u%02u%02u_%02u%02u%02u_%03u.bmp",
                      st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
        const std::string path = dir + name;
        if (write_screenshot_bmp(path, sys.gs.out, sys.gs.out_w, sys.gs.out_h)) {
            std::string t = "Manta - screenshot saved: " + path;
            SetWindowTextA(hwnd, t.c_str());
        } else {
            MessageBoxA(hwnd, "Could not save the screenshot.", "Manta", MB_OK | MB_ICONWARNING);
        }
    }

    // ---- window ----
    void close() {
        running = false;
        sys.exit_requested = sys.halt_cpu = true;
    }

    void resize_client() {
        RECT r = {0, 0, client_w, client_h};
        AdjustWindowRect(&r, kWindowed, TRUE);
        SetWindowPos(hwnd, nullptr, 0, 0, r.right - r.left, r.bottom - r.top, SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE | SWP_NOCOPYBITS);
    }

    void set_fullscreen(bool on) {
        if (on == fullscreen) return;
        fullscreen = on;
        if (on) {
            placement.length = sizeof(placement);
            GetWindowPlacement(hwnd, &placement);
            MONITORINFO mi = {};
            mi.cbSize = sizeof(mi);
            GetMonitorInfoA(MonitorFromWindow(hwnd, MONITOR_DEFAULTTONEAREST), &mi);
            const RECT& m = mi.rcMonitor;
            SetMenu(hwnd, nullptr);
            SetWindowLongPtrA(hwnd, GWL_STYLE, (LONG_PTR)(WS_POPUP | (IsWindowVisible(hwnd) ? WS_VISIBLE : 0)));
            SetWindowPos(hwnd, HWND_TOP, m.left, m.top, m.right - m.left, m.bottom - m.top, SWP_FRAMECHANGED);
        } else {
            SetWindowLongPtrA(hwnd, GWL_STYLE, (LONG_PTR)(kWindowed | WS_VISIBLE));
            SetMenu(hwnd, menu);
            SetWindowPlacement(hwnd, &placement);
            SetWindowPos(hwnd, nullptr, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_FRAMECHANGED);
        }
    }

    void paint() {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(hwnd, &ps);
        RECT cr;
        GetClientRect(hwnd, &cr);
        const int w = cr.right, h = cr.bottom;
        const Gs& gs = sys.gs;
        if (w > 0 && h > 0) {
            const bool has_picture = gs.out_w > 0 && gs.out_h > 0 && gs.out.size() >= (size_t)gs.out_w * gs.out_h;
            if (active_renderer == kRendererOpenGL && gl.ready()) {
                gl.present(has_picture ? gs.out.data() : nullptr, has_picture ? gs.out_w : 0,
                           has_picture ? gs.out_h : 0, settings.aspect, settings.filter, w, h);
            } else {
                const Rect r = fit_picture(w, h, settings.aspect);
                back.assign((size_t)w * h, 0);
                if (has_picture)
                    scaler.run(gs.out.data(), gs.out_w, gs.out_h, back.data() + (size_t)r.y * w + r.x, (size_t)w, r.w,
                               r.h, settings.filter, false);
                BITMAPINFO bi = {};
                bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
                bi.bmiHeader.biWidth = w;
                bi.bmiHeader.biHeight = -h;  // top-down
                bi.bmiHeader.biPlanes = 1;
                bi.bmiHeader.biBitCount = 32;
                bi.bmiHeader.biCompression = BI_RGB;
                SetDIBitsToDevice(dc, 0, 0, (DWORD)w, (DWORD)h, 0, 0, 0, (UINT)h, back.data(), &bi, DIB_RGB_COLORS);
            }
        }
        EndPaint(hwnd, &ps);
    }

    // ---- timing ----
    void count_frame() {
        fps_frames++;
        const double t = std::chrono::duration<double>(Clock::now() - fps_start).count();
        if (t < 1.0) return;
        fps = (int)(fps_frames / t + 0.5);
        fps_frames = 0;
        fps_start = Clock::now();
        if (settings.show_fps && capture < 0) update_title();
    }

    void pace() {
        const auto period = std::chrono::nanoseconds(16683350);  // 59.94 Hz
        const auto now = Clock::now();
        if (next_frame.time_since_epoch().count() == 0 || now > next_frame + period * 3) next_frame = now;
        // Sleep is only accurate to about a millisecond or two; yield for the rest.
        while (Clock::now() < next_frame) {
            if (next_frame - Clock::now() > std::chrono::milliseconds(3)) std::this_thread::sleep_for(std::chrono::milliseconds(1));
            else std::this_thread::yield();
        }
        next_frame += period;
    }

    // ---- input ----
    void update_pad() {
        const bool active = GetForegroundWindow() == hwnd && capture < 0 && !(GetAsyncKeyState(VK_MENU) & 0x8000);
        auto held = [&](int input) { return active && (GetAsyncKeyState(settings.keys[input]) & 0x8000) != 0; };
        u16 buttons = 0;
        for (int i = 0; i < kButtonCount; i++)
            if (held(i)) buttons |= (u16)(1u << i);
        auto axis = [&](int first) {
            const bool neg = held(first), pos = held(first + 1);
            return (u8)(neg == pos ? 0x80 : (neg ? 0x00 : 0xFF));
        };
        u8 lx = axis(16), ly = axis(18), rx = axis(20), ry = axis(22);

        gamepad.poll(hwnd, active);
        if (pad_connected != gamepad.connected() || pad_name != gamepad.name()) {
            pad_connected = gamepad.connected();
            pad_name = gamepad.name();
            update_gamepad_menu();
        }
        if (active) {
            const GamepadState& gp = gamepad.state();
            buttons |= gp.buttons;
            if (lx == 0x80) lx = gp.lx;
            if (ly == 0x80) ly = gp.ly;
            if (rx == 0x80) rx = gp.rx;
            if (ry == 0x80) ry = gp.ry;
        }
        sys.pad.buttons = buttons;
        sys.pad.lx = lx;
        sys.pad.ly = ly;
        sys.pad.rx = rx;
        sys.pad.ry = ry;
        sys.pad.skip_movies = settings.skip_movies;
    }

    void key_down(int vk) {
        if (capture >= 0) {
            if (vk == VK_F11) return;  // reserved
            if (vk != VK_ESCAPE) {
                settings.bind(capture, vk);
                save();
            }
            capture = -1;
            refresh_menu();
            update_title();
        } else if (vk == VK_F11) {
            command(kCmdFullscreen);
        } else if (vk == VK_F12) {
            save_screenshot();
        } else if (vk == VK_ESCAPE) {
            if (fullscreen) command(kCmdFullscreen);
            else close();
        }
    }

    static LRESULT CALLBACK proc(HWND h, UINT msg, WPARAM wp, LPARAM lp) {
        if (msg == WM_NCCREATE)
            SetWindowLongPtrA(h, GWLP_USERDATA, (LONG_PTR)((CREATESTRUCTA*)lp)->lpCreateParams);
        Window* w = (Window*)GetWindowLongPtrA(h, GWLP_USERDATA);
        if (w && w->hwnd) {
            switch (msg) {
                case WM_CLOSE: w->close(); return 0;
                case WM_DESTROY: w->hwnd = nullptr; return 0;
                case WM_COMMAND: w->command(LOWORD(wp)); return 0;
                case WM_PAINT: w->paint(); return 0;
                case WM_ERASEBKGND: return 1;
                case WM_SETCURSOR:
                    if (w->fullscreen) { SetCursor(nullptr); return TRUE; }
                    break;
                case WM_KEYDOWN:
                    if (!(lp & (1 << 30))) w->key_down((int)wp);
                    return 0;
                case WM_SYSKEYDOWN:
                    if (wp == VK_RETURN && !(lp & (1 << 30))) { w->command(kCmdFullscreen); return 0; }
                    break;
                default: break;
            }
        }
        return DefWindowProcA(h, msg, wp, lp);
    }
};

}  // namespace

bool run_window(System& sys, const WindowOptions& options) {
    Window w(sys, options);
    if (!w.open()) return false;
    w.run();
    return true;
}

#else

bool run_window(System&, const WindowOptions&) { return false; }

#endif
