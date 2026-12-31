#include "gamepad.h"

#if defined(_WIN32)

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef DIRECTINPUT_VERSION
#define DIRECTINPUT_VERSION 0x0800
#endif
#include <windows.h>
#include <dinput.h>
#include <xinput.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstring>
#include <string>

namespace {

using Clock = std::chrono::steady_clock;

std::string lower_ascii(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

struct AxisInfo {
    bool present = false;
    LONG lo = 0, hi = 65535;
};

s32 normalize_axis(LONG v, const AxisInfo& a) {
    if (!a.present || a.hi <= a.lo) return 0;
    s64 x = ((s64)v - (s64)a.lo) * 65535 / ((s64)a.hi - (s64)a.lo);
    if (x < 0) x = 0;
    if (x > 65535) x = 65535;
    return (s32)x - 32768;
}

}  // namespace

struct GamepadImpl {
    // XInput (loaded dynamically so the exe does not depend on a specific xinput DLL).
    HMODULE xinput_dll = nullptr;
    DWORD(WINAPI* xinput_get_state)(DWORD, XINPUT_STATE*) = nullptr;
    bool xinput_checked = false;
    int xinput_index = -1;

    // DirectInput fallback for DualShock/DualSense/Switch/generic controllers.
    bool com_checked = false, com_should_uninit = false;
    bool di_checked = false;
    IDirectInput8A* di = nullptr;
    IDirectInputDevice8A* dev = nullptr;
    std::string di_name;
    AxisInfo ax, ay, arx, ary, az, arz;
    bool scanned = false;
    Clock::time_point last_scan{};

    Clock::time_point last_poll{};
    bool polled = false;

    ~GamepadImpl() { shutdown(); }

    void shutdown() {
        release_device();
        if (di) {
            di->Release();
            di = nullptr;
        }
        if (xinput_dll) {
            FreeLibrary(xinput_dll);
            xinput_dll = nullptr;
        }
        if (com_should_uninit) {
            CoUninitialize();
            com_should_uninit = false;
        }
    }

    void release_device() {
        if (dev) {
            dev->Unacquire();
            dev->Release();
            dev = nullptr;
        }
        di_name.clear();
    }

    void ensure_xinput() {
        if (xinput_checked) return;
        xinput_checked = true;
        const wchar_t* dlls[] = {L"xinput1_4.dll", L"xinput1_3.dll", L"xinput9_1_0.dll"};
        for (const wchar_t* dll : dlls) {
            HMODULE m = LoadLibraryW(dll);
            if (!m) continue;
            auto fn = (decltype(xinput_get_state))GetProcAddress(m, "XInputGetState");
            if (fn) {
                xinput_dll = m;
                xinput_get_state = fn;
                return;
            }
            FreeLibrary(m);
        }
    }

    bool ensure_dinput() {
        if (di_checked) return di != nullptr;
        di_checked = true;
        if (!com_checked) {
            com_checked = true;
            const HRESULT hr = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
            if (SUCCEEDED(hr)) com_should_uninit = true;
        }
        IDirectInput8A* out = nullptr;
        const HRESULT hr = DirectInput8Create(GetModuleHandleW(nullptr), DIRECTINPUT_VERSION,
                                              IID_IDirectInput8A, (void**)&out, nullptr);
        if (FAILED(hr)) return false;
        di = out;
        return true;
    }

    static void query_axis(IDirectInputDevice8A* d, DWORD offset, AxisInfo& a) {
        DIDEVICEOBJECTINSTANCEA info;
        std::memset(&info, 0, sizeof(info));
        info.dwSize = sizeof(info);
        if (FAILED(d->GetObjectInfo(&info, offset, DIPH_BYOFFSET))) return;
        a.present = true;
        DIPROPRANGE pr;
        std::memset(&pr, 0, sizeof(pr));
        pr.diph.dwSize = sizeof(pr);
        pr.diph.dwHeaderSize = sizeof(DIPROPHEADER);
        pr.diph.dwObj = offset;
        pr.diph.dwHow = DIPH_BYOFFSET;
        if (SUCCEEDED(d->GetProperty(DIPROP_RANGE, &pr.diph)) && pr.lMax > pr.lMin) {
            a.lo = pr.lMin;
            a.hi = pr.lMax;
        }
    }

    static BOOL CALLBACK enumerate_cb(LPCDIDEVICEINSTANCEA inst, LPVOID ctx) {
        GamepadImpl* self = (GamepadImpl*)ctx;
        if (!self || !self->di || self->dev) return DIENUM_STOP;
        IDirectInputDevice8A* d = nullptr;
        if (FAILED(self->di->CreateDevice(inst->guidInstance, &d, nullptr))) return DIENUM_CONTINUE;
        if (FAILED(d->SetDataFormat(&c_dfDIJoystick2))) {
            d->Release();
            return DIENUM_CONTINUE;
        }
        if (FAILED(d->SetCooperativeLevel(self->hwnd, DISCL_FOREGROUND | DISCL_NONEXCLUSIVE))) {
            d->Release();
            return DIENUM_CONTINUE;
        }
        d->Acquire();  // best-effort; poll() retries Acquire
        self->dev = d;
        self->di_name = inst->tszProductName;
        self->ax = self->ay = self->arx = self->ary = self->az = self->arz = AxisInfo();
        query_axis(d, DIJOFS_X, self->ax);
        query_axis(d, DIJOFS_Y, self->ay);
        query_axis(d, DIJOFS_RX, self->arx);
        query_axis(d, DIJOFS_RY, self->ary);
        query_axis(d, DIJOFS_Z, self->az);
        query_axis(d, DIJOFS_RZ, self->arz);
        return DIENUM_STOP;
    }

    HWND hwnd = nullptr;

    void enumerate_dinput() {
        if (!di || dev || !hwnd) return;
        di->EnumDevices(DI8DEVCLASS_GAMECTRL, &GamepadImpl::enumerate_cb, this, DIEDFL_ATTACHEDONLY);
    }

    static void map_dinput(const std::string& device_name, const DIJOYSTATE2& js, const GamepadImpl& self,
                           GamepadState& out) {
        out = GamepadState();
        const std::string low = lower_ascii(device_name);
        auto has = [&](const char* s) { return low.find(s) != std::string::npos; };
        const bool sony = has("dualshock") || has("dualsense") || has("wireless controller") ||
                          has("sony") || has("ps4") || has("ps5") || has("playstation");
        const bool nintendo = has("pro controller") || has("nintendo") || has("joy-con") || has("switch");

        auto pressed = [&](int i) { return i >= 0 && i < 128 && (js.rgbButtons[i] & 0x80) != 0; };
        auto set = [&](int i, u16 guest) {
            if (pressed(i)) out.buttons |= guest;
        };
        if (sony) {
            // DualShock 4 / DualSense HID order: Square, Cross, Circle, Triangle, L1, R1, L2, R2, ...
            set(0, 0x8000);  // Square
            set(1, 0x4000);  // Cross
            set(2, 0x2000);  // Circle
            set(3, 0x1000);  // Triangle
            set(4, 0x0400);  // L1
            set(5, 0x0800);  // R1
            set(6, 0x0100);  // L2
            set(7, 0x0200);  // R2
            set(8, 0x0001);  // Share/Create -> Select
            set(9, 0x0008);  // Options -> Start
            set(10, 0x0002); // L3
            set(11, 0x0004); // R3
        } else if (nintendo) {
            // Switch Pro Controller HID button order (best-effort).
            set(0, 0x8000);  // Y (left) -> Square
            set(1, 0x1000);  // X (top) -> Triangle
            set(2, 0x4000);  // B (bottom) -> Cross
            set(3, 0x2000);  // A (right) -> Circle
            set(6, 0x0800);  // R -> R1
            set(7, 0x0200);  // ZR -> R2
            set(8, 0x0001);  // Minus -> Select
            set(9, 0x0008);  // Plus -> Start
            set(10, 0x0004); // R3
            set(11, 0x0002); // L3
            set(14, 0x0400); // L -> L1
            set(15, 0x0100); // ZL -> L2
        } else {
            // Xbox-style generic DirectInput layout: A, B, X, Y, LB, RB, LT, RT, Back, Start, ...
            set(0, 0x4000);  // A -> Cross
            set(1, 0x2000);  // B -> Circle
            set(2, 0x8000);  // X -> Square
            set(3, 0x1000);  // Y -> Triangle
            set(4, 0x0400);  // LB -> L1
            set(5, 0x0800);  // RB -> R1
            set(6, 0x0100);  // LT -> L2
            set(7, 0x0200);  // RT -> R2
            set(8, 0x0001);  // Back -> Select
            set(9, 0x0008);  // Start
            set(10, 0x0002); // L3
            set(11, 0x0004); // R3
        }

        const DWORD raw_pov = LOWORD(js.rgdwPOV[0]);
        if (raw_pov != 0xFFFF) {
            if (raw_pov <= 4500 || raw_pov >= 31500) out.buttons |= 0x0010;  // Up
            if (raw_pov >= 4500 && raw_pov <= 13500) out.buttons |= 0x0020;   // Right
            if (raw_pov >= 13500 && raw_pov <= 22500) out.buttons |= 0x0040;  // Down
            if (raw_pov >= 22500 && raw_pov <= 31500) out.buttons |= 0x0080;  // Left
        }

        // DirectInput Y axes grow downward, matching the guest pad layout.
        if (self.ax.present)
            out.lx = pad_axis_from_signed(normalize_axis(js.lX, self.ax), 1500);
        if (self.ay.present)
            out.ly = pad_axis_from_signed(normalize_axis(js.lY, self.ay), 1500);

        auto analog_trigger = [](LONG v, const AxisInfo& a) {
            if (!a.present || a.hi <= a.lo) return false;
            const s64 x = ((s64)v - a.lo) * 65535 / ((s64)a.hi - a.lo);
            return x >= 39000;  // ~60% of travel
        };
        if (sony && (self.az.present || self.arz.present)) {
            // DualShock 4 / DualSense HID: right stick on Z/Rz, analog triggers on Rx/Ry.
            if (self.az.present)
                out.rx = pad_axis_from_signed(normalize_axis(js.lZ, self.az), 1500);
            if (self.arz.present)
                out.ry = pad_axis_from_signed(normalize_axis(js.lRz, self.arz), 1500);
            if (analog_trigger(js.lRx, self.arx)) out.buttons |= 0x0100;  // L2
            if (analog_trigger(js.lRy, self.ary)) out.buttons |= 0x0200;  // R2
        } else {
            // Xbox-style generic pads: Rx/Ry are the right stick; some pads use Z/Rz.
            if (self.arx.present)
                out.rx = pad_axis_from_signed(normalize_axis(js.lRx, self.arx), 1500);
            else if (self.az.present)
                out.rx = pad_axis_from_signed(normalize_axis(js.lZ, self.az), 1500);
            if (self.ary.present)
                out.ry = pad_axis_from_signed(normalize_axis(js.lRy, self.ary), 1500);
            else if (self.arz.present)
                out.ry = pad_axis_from_signed(normalize_axis(js.lRz, self.arz), 1500);
        }
    }

    bool poll_dinput(GamepadState& out) {
        if (!dev) return false;
        HRESULT hr = dev->Poll();
        if (FAILED(hr)) {
            if (FAILED(dev->Acquire())) {
                release_device();
                return false;
            }
            dev->Poll();
        }
        DIJOYSTATE2 js;
        std::memset(&js, 0, sizeof(js));
        hr = dev->GetDeviceState(sizeof(js), &js);
        if (FAILED(hr)) {
            if (SUCCEEDED(dev->Acquire())) hr = dev->GetDeviceState(sizeof(js), &js);
            if (FAILED(hr)) {
                release_device();
                return false;
            }
        }
        map_dinput(di_name, js, *this, out);
        return true;
    }

    void poll(GamepadState& state, bool& connected, std::string& name, void* native_window) {
        const auto now = Clock::now();
        if (polled && now - last_poll < std::chrono::milliseconds(4)) return;
        polled = true;
        last_poll = now;
        hwnd = (HWND)native_window;

        // 1. Prefer XInput controllers (Xbox 360/One/Series and XInput-compatible pads).
        ensure_xinput();
        if (xinput_get_state) {
            XINPUT_STATE xs;
            std::memset(&xs, 0, sizeof(xs));
            if (xinput_index >= 0 && xinput_get_state((DWORD)xinput_index, &xs) != ERROR_SUCCESS)
                xinput_index = -1;
            if (xinput_index < 0) {
                for (DWORD i = 0; i < 4; i++) {
                    if (xinput_get_state(i, &xs) == ERROR_SUCCESS) {
                        xinput_index = (int)i;
                        break;
                    }
                }
            }
            if (xinput_index >= 0) {
                connected = true;
                name = "XInput #" + std::to_string(xinput_index);
                state = map_xinput_state(xs.Gamepad.wButtons, xs.Gamepad.bLeftTrigger, xs.Gamepad.bRightTrigger,
                                         xs.Gamepad.sThumbLX, xs.Gamepad.sThumbLY, xs.Gamepad.sThumbRX,
                                         xs.Gamepad.sThumbRY);
                if (dev) release_device();
                return;
            }
        }

        // 2. Fall back to DirectInput for DualShock/DualSense/Switch/generic pads.
        if (ensure_dinput()) {
            if (!dev) {
                if (!scanned || now - last_scan >= std::chrono::seconds(1)) {
                    scanned = true;
                    last_scan = now;
                    enumerate_dinput();
                }
            }
            if (dev && poll_dinput(state)) {
                connected = true;
                name = di_name.empty() ? "DirectInput pad" : di_name;
                return;
            }
        }

        connected = false;
        name.clear();
        state = GamepadState();
    }
};

Gamepad::Gamepad() : impl_(new GamepadImpl()) {}

Gamepad::~Gamepad() = default;

void Gamepad::poll(void* native_window, bool window_active) {
    if (!window_active) {
        state_ = GamepadState();
        return;
    }
    impl_->poll(state_, connected_, name_, native_window);
}

#else

struct GamepadImpl {};

Gamepad::Gamepad() : impl_(new GamepadImpl()) {}
Gamepad::~Gamepad() = default;
void Gamepad::poll(void* native_window, bool window_active) {
    (void)native_window;
    (void)window_active;
    state_ = GamepadState();
    connected_ = false;
    name_.clear();
}

#endif
