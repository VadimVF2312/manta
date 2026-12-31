// Settings and picture scaling shared by the PC and Switch frontends.
#pragma once

#include "common.h"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace frontend {

// ---------------------------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------------------------
enum Aspect { kAspect4x3 = 0, kAspect16x9, kAspectStretch, kAspectCount };
enum Filter { kFilterNearest = 0, kFilterLinear, kFilterCount };
enum Layout { kLayoutPosition = 0, kLayoutLetters, kLayoutCount };  // Switch face buttons
// Presentation backend: CPU scaling into the framebuffer, or GPU textured quad (WGL on PC,
// EGL/OpenGL ES on Switch). Both fall back to Software when the OpenGL context cannot start.
enum Renderer { kRendererSoftware = 0, kRendererOpenGL, kRendererCount };

inline const char* const kAspectNames[kAspectCount] = {"4:3", "16:9", "Stretch"};
inline const char* const kFilterNames[kFilterCount] = {"Sharp (nearest)", "Smooth (bilinear)"};
inline const char* const kLayoutNames[kLayoutCount] = {"By position (B = Cross)", "By letter (A = Cross)"};
inline const char* const kRendererNames[kRendererCount] = {"Software", "OpenGL"};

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
    int renderer = kRendererOpenGL;
    // Console convention: A (right) confirms = PS2 Cross, B (bottom) cancels = PS2 Circle.
    // The positional layout is still available in the settings screen.
    int layout = kLayoutLetters;
    bool fullscreen = false;
    bool frame_limit = true;
    bool show_fps = false;
    bool skip_movies = false;  // tap Start automatically while a video is playing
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

    static constexpr int kSettingsVersion = 3;

    // Missing files and unknown or out-of-range values leave the defaults in place.
    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f) return false;
        std::string line;
        bool has_version = false;
        while (std::getline(f, line)) {
            const size_t eq = line.find('=');
            if (line.empty() || line[0] == '#' || eq == std::string::npos) continue;
            const std::string key = line.substr(0, eq);
            const char* text = line.c_str() + eq + 1;
            char* end = nullptr;
            const long v = std::strtol(text, &end, 10);
            if (end == text) continue;
            if (key == "version") { has_version = true; continue; }
            auto set = [&](const char* name, int& dst, long lo, long hi) {
                if (key == name && v >= lo && v <= hi) dst = (int)v;
            };
            auto flag = [&](const char* name, bool& dst) { if (key == name) dst = v != 0; };
            set("width", width, 320, 7680);
            set("height", height, 240, 4320);
            set("aspect", aspect, 0, kAspectCount - 1);
            set("filter", filter, 0, kFilterCount - 1);
            set("renderer", renderer, 0, kRendererCount - 1);
            set("layout", layout, 0, kLayoutCount - 1);
            flag("fullscreen", fullscreen);
            flag("frame_limit", frame_limit);
            flag("show_fps", show_fps);
            flag("skip_movies", skip_movies);
            for (int i = 0; i < kInputCount; i++) set(key_name(i).c_str(), keys[i], 1, 254);
        }
        // Files written before version=2 stored the old positional default (layout=0) even
        // when the user never changed it. Move those to the A=Cross default once; explicit
        // choices in version=2 files are kept as-is.
        if (!has_version && layout == kLayoutPosition) layout = kLayoutLetters;
        return true;
    }

    bool save(const std::string& path) const {
        std::ofstream f(path, std::ios::trunc);
        if (!f) return false;
        f << "# Manta settings\n"
          << "version=" << kSettingsVersion << "\n"
          << "width=" << width << "\nheight=" << height
          << "\n# aspect: 0 = 4:3, 1 = 16:9, 2 = stretch\naspect=" << aspect
          << "\n# filter: 0 = nearest, 1 = bilinear\nfilter=" << filter
          << "\n# renderer: 0 = software, 1 = OpenGL\nrenderer=" << renderer
          << "\n# layout (Switch): 0 = by position, 1 = by letter\nlayout=" << layout
          << "\nfullscreen=" << fullscreen << "\nframe_limit=" << frame_limit << "\nshow_fps=" << show_fps
          << "\nskip_movies=" << skip_movies << "\n# keyboard bindings (PC): virtual key codes\n";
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
            sw_ = sw;
            dw_ = dw;
            filter_ = filter;
            rebuild_map(dw);
        }
        if (rows_[0].px.size() != (size_t)dw) {
            rows_[0].px.resize((size_t)dw);
            rows_[1].px.resize((size_t)dw);
        }
        rows_[0].y = rows_[1].y = -1;
        for (int y = 0; y < dh; y++) {
            const Tap t = locate(y, sh, dh, filter);
            const u32* a = row(src, sw, t.a, t.b, swap_rb);
            u32* out = dst + (size_t)y * stride;
            if (!t.f) {
                std::copy(a, a + dw, out);
                continue;
            }
            const u32* b = row(src, sw, t.b, t.a, swap_rb);
            vertical_mix(a, b, out, dw, t.f, swap_rb);
        }
    }

private:
    struct Tap { int a, b; u32 f; };  // two source positions and the weight of b, 0..255
    struct Row { int y = -1; std::vector<u32> px; };
    std::vector<Tap> map_;
    Row rows_[2];
    int sw_ = 0, dw_ = 0, filter_ = -1;

    void rebuild_map(int dw) {
        map_.resize((size_t)dw);
        for (int x = 0; x < dw; x++) map_[(size_t)x] = locate(x, sw_, dw, filter_);
    }

    static void vertical_mix(const u32* a, const u32* b, u32* out, int n, u32 f, bool swap_rb) {
#if defined(__aarch64__)
        // Bytewise bilinear blend, 16 pixels per iteration. The weight sum is 256, so each
        // widened 8-bit product/sum fits a 16-bit lane and matches the scalar mix exactly.
        const uint16x8_t k0 = vdupq_n_u16((u16)(256u - f));
        const uint16x8_t k1 = vdupq_n_u16((u16)f);
        const uint8x16_t alpha = vdupq_n_u8(swap_rb ? 0xFFu : 0x00u);
        auto blend = [&](uint8x16_t va, uint8x16_t vb) -> uint8x16_t {
            const uint16x8_t plo = vaddq_u16(vmulq_u16(vmovl_u8(vget_low_u8(va)), k0),
                                             vmulq_u16(vmovl_u8(vget_low_u8(vb)), k1));
            const uint16x8_t phi = vaddq_u16(vmulq_u16(vmovl_u8(vget_high_u8(va)), k0),
                                             vmulq_u16(vmovl_u8(vget_high_u8(vb)), k1));
            return vcombine_u8(vshrn_n_u16(plo, 8), vshrn_n_u16(phi, 8));
        };
        int x = 0;
        for (; x + 16 <= n; x += 16) {
            const uint8x16x4_t ca = vld4q_u8(reinterpret_cast<const u8*>(a + x));
            const uint8x16x4_t cb = vld4q_u8(reinterpret_cast<const u8*>(b + x));
            uint8x16x4_t o;
            o.val[0] = blend(ca.val[0], cb.val[0]);
            o.val[1] = blend(ca.val[1], cb.val[1]);
            o.val[2] = blend(ca.val[2], cb.val[2]);
            o.val[3] = alpha;
            vst4q_u8(reinterpret_cast<u8*>(out + x), o);
        }
        const u32 a_alpha = swap_rb ? 0xFF000000u : 0u;
        for (; x < n; x++) out[x] = mix(a[x], b[x], f) | a_alpha;
#else
        const u32 a_alpha = swap_rb ? 0xFF000000u : 0u;
        for (int x = 0; x < n; x++) out[x] = mix(a[x], b[x], f) | a_alpha;
#endif
    }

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
