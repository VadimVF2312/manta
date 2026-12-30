// Settings and picture scaling shared by the PC and Switch frontends.
#pragma once

#include "common.h"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace frontend {

// ---------------------------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------------------------
enum Aspect { kAspect4x3 = 0, kAspect16x9, kAspectStretch, kAspectCount };
enum Filter { kFilterNearest = 0, kFilterLinear, kFilterCount };
enum Layout { kLayoutPosition = 0, kLayoutLetters, kLayoutCount };  // Switch face buttons

inline const char* const kAspectNames[kAspectCount] = {"4:3", "16:9", "Stretch"};
inline const char* const kFilterNames[kFilterCount] = {"Sharp (nearest)", "Smooth (bilinear)"};
inline const char* const kLayoutNames[kLayoutCount] = {"By position (B = Cross)", "By letter (A = Cross)"};

struct Resolution { int w, h; };
inline constexpr Resolution kResolutions[] = {
    {640, 480}, {960, 720}, {1280, 720}, {1280, 960}, {1600, 900}, {1600, 1200}, {1920, 1080}, {2560, 1440}, {3840, 2160},
};

// Pad inputs that can be bound to keys: 16 buttons in PAD_* bit order, then stick directions.
inline constexpr int kButtonCount = 16, kInputCount = 24;
inline const char* const kInputNames[kInputCount] = {
    "Select", "L3", "R3", "Start", "Up", "Right", "Down", "Left",
    "L2", "R2", "L1", "R1", "Triangle", "Circle", "Cross", "Square",
    "Left stick left", "Left stick right", "Left stick up", "Left stick down",
    "Right stick left", "Right stick right", "Right stick up", "Right stick down",
};
// Win32 virtual key codes.
inline constexpr int kDefaultKeys[kInputCount] = {
    0x08, 'F', 'G', 0x0D, 0x26, 0x27, 0x28, 0x25,
    '1', '3', 'Q', 'E', 'V', 'C', 'X', 'Z',
    'A', 'D', 'W', 'S', 'J', 'L', 'I', 'K',
};

struct Settings {
    int width = 960, height = 720;  // PC: window client area; Switch: output framebuffer
    int aspect = kAspect4x3;
    int filter = kFilterLinear;
    int layout = kLayoutPosition;
    bool fullscreen = false;
    bool frame_limit = true;
    bool show_fps = false;
    int keys[kInputCount];

    Settings() { reset_keys(); }
    void reset_keys() { std::copy(kDefaultKeys, kDefaultKeys + kInputCount, keys); }

    // Binds a key; an input that already used it takes over the old key, so no key is shared.
    void bind(int input, int key) {
        for (int& k : keys)
            if (k == key) k = keys[input];
        keys[input] = key;
    }

    static std::string key_name(int input) {
        std::string s = std::string("key ") + kInputNames[input];
        for (char& c : s) c = c == ' ' ? '_' : (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
        return s;
    }

    // Missing files and unknown or out-of-range values leave the defaults in place.
    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f) return false;
        std::string line;
        while (std::getline(f, line)) {
            const size_t eq = line.find('=');
            if (line.empty() || line[0] == '#' || eq == std::string::npos) continue;
            const std::string key = line.substr(0, eq);
            const char* text = line.c_str() + eq + 1;
            char* end = nullptr;
            const long v = std::strtol(text, &end, 10);
            if (end == text) continue;
            auto set = [&](const char* name, int& dst, long lo, long hi) {
                if (key == name && v >= lo && v <= hi) dst = (int)v;
            };
            auto flag = [&](const char* name, bool& dst) { if (key == name) dst = v != 0; };
            set("width", width, 320, 7680);
            set("height", height, 240, 4320);
            set("aspect", aspect, 0, kAspectCount - 1);
            set("filter", filter, 0, kFilterCount - 1);
            set("layout", layout, 0, kLayoutCount - 1);
            flag("fullscreen", fullscreen);
            flag("frame_limit", frame_limit);
            flag("show_fps", show_fps);
            for (int i = 0; i < kInputCount; i++) set(key_name(i).c_str(), keys[i], 1, 254);
        }
        return true;
    }

    bool save(const std::string& path) const {
        std::ofstream f(path, std::ios::trunc);
        if (!f) return false;
        f << "# Manta settings\n"
          << "width=" << width << "\nheight=" << height
          << "\n# aspect: 0 = 4:3, 1 = 16:9, 2 = stretch\naspect=" << aspect
          << "\n# filter: 0 = nearest, 1 = bilinear\nfilter=" << filter
          << "\n# layout (Switch): 0 = by position, 1 = by letter\nlayout=" << layout
          << "\nfullscreen=" << fullscreen << "\nframe_limit=" << frame_limit << "\nshow_fps=" << show_fps
          << "\n# keyboard bindings (PC): virtual key codes\n";
        for (int i = 0; i < kInputCount; i++) f << key_name(i) << "=" << keys[i] << "\n";
        f.flush();
        return (bool)f;
    }
};

// ---------------------------------------------------------------------------------------------
// Picture scaling
// ---------------------------------------------------------------------------------------------
struct Rect { int x = 0, y = 0, w = 0, h = 0; };

// Largest centred rectangle with the requested shape. The console's 640x448 picture is meant
// for a 4:3 or 16:9 screen, so its own pixel dimensions do not matter here.
inline Rect fit_picture(int out_w, int out_h, int aspect) {
    Rect r{0, 0, std::max(out_w, 1), std::max(out_h, 1)};
    if (aspect == kAspectStretch) return r;
    const int an = aspect == kAspect16x9 ? 16 : 4, ad = aspect == kAspect16x9 ? 9 : 3;
    const int w = (int)((s64)r.h * an / ad);
    if (w <= r.w) {
        r.x = (r.w - w) / 2;
        r.w = std::max(w, 1);
    } else {
        const int h = (int)((s64)r.w * ad / an);
        r.y = (r.h - h) / 2;
        r.h = std::max(h, 1);
    }
    return r;
}

class Scaler {
public:
    // Scales 0x00RRGGBB pixels into dst (stride in pixels). With swap_rb the result is
    // 0xFFBBGGRR, the Switch framebuffer layout.
    void run(const u32* src, int sw, int sh, u32* dst, size_t stride, int dw, int dh, int filter, bool swap_rb) {
        if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0) return;
        if (sw != sw_ || dw != dw_ || filter != filter_) {
            sw_ = sw; dw_ = dw; filter_ = filter;
            map_.resize((size_t)dw);
            for (int x = 0; x < dw; x++) map_[(size_t)x] = locate(x, sw, dw, filter);
        }
        for (Row& r : rows_) { r.y = -1; r.px.resize((size_t)dw); }
        for (int y = 0; y < dh; y++) {
            const Tap t = locate(y, sh, dh, filter);
            const u32* a = row(src, sw, t.a, t.b, swap_rb);
            u32* out = dst + (size_t)y * stride;
            if (!t.f) {
                std::copy(a, a + dw, out);
                continue;
            }
            const u32* b = row(src, sw, t.b, t.a, swap_rb);
            for (int x = 0; x < dw; x++) out[x] = mix(a[x], b[x], t.f) | (swap_rb ? 0xFF000000u : 0u);
        }
    }

private:
    struct Tap { int a, b; u32 f; };  // two source positions and the weight of b, 0..255
    struct Row { int y = -1; std::vector<u32> px; };
    std::vector<Tap> map_;
    Row rows_[2];
    int sw_ = 0, dw_ = 0, filter_ = -1;

    static Tap locate(int i, int src, int dst, int filter) {
        if (filter == kFilterNearest || src == dst) {
            const int a = (int)((s64)i * src / dst);
            return {a, a, 0};
        }
        // Pixel centres: (i + 0.5) * src / dst - 0.5, with 8 fraction bits.
        const s64 p = std::max<s64>(((s64)(2 * i + 1) * src * 256) / (2 * (s64)dst) - 128, 0);
        const int a = std::min((int)(p >> 8), src - 1), b = std::min(a + 1, src - 1);
        return {a, b, a == b ? 0u : (u32)(p & 255)};
    }
    static u32 mix(u32 a, u32 b, u32 f) {
        const u32 rb = ((a & 0xFF00FFu) * (256 - f) + (b & 0xFF00FFu) * f) >> 8;
        const u32 g = ((a & 0x00FF00u) * (256 - f) + (b & 0x00FF00u) * f) >> 8;
        return (rb & 0xFF00FFu) | (g & 0x00FF00u);
    }
    // Horizontally scaled source row; `keep` is the other row the caller still needs.
    const u32* row(const u32* src, int sw, int y, int keep, bool swap_rb) {
        for (Row& r : rows_)
            if (r.y == y) return r.px.data();
        Row& r = rows_[0].y == keep ? rows_[1] : rows_[0];
        r.y = y;
        const u32* line = src + (size_t)y * sw;
        for (int x = 0; x < dw_; x++) {
            const Tap& t = map_[(size_t)x];
            u32 c = t.f ? mix(line[t.a], line[t.b], t.f) : line[t.a];
            if (swap_rb) c = ((c >> 16) & 0xFFu) | (c & 0xFF00u) | ((c & 0xFFu) << 16) | 0xFF000000u;
            r.px[(size_t)x] = c;
        }
        return r.px.data();
    }
};

}  // namespace frontend
