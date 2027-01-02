// Manta Switch frontend: a libnx homebrew NRO (manta.nro).
//
// Menu: scans sdmc:/manta/games/ for .elf files, .iso/.img/.bin disc images
// (ISO9660/UDF, plain or raw 2352-byte sectors) and extracted disc folders
// (containing SYSTEM.CNF), and runs the selected program.
// While a program runs, the GS output is scaled into a 1280x720 framebuffer.
// The EE core is statically recompiled to AArch64 at run time by src/ee/translate.cpp;
// the JIT code buffer is allocated through libnx's JIT API (jitCreate).
#include <switch.h>

#include <dirent.h>
#include <sys/stat.h>

#include <algorithm>
#include <cstdarg>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "../src/system.h"
#include "../src/audio.h"
#include "../src/loader/elf.h"
#include "../src/loader/iso.h"
#include "../src/loader/dir_disc.h"
#include "../src/ee/cpu.h"
#include "../src/version.h"
#include "../src/frontend.h"
#include "font8x8.h"
#include "gl_renderer.h"

// ---------------------------------------------------------------------------------------------
// JIT platform hooks (see src/system.h)
// ---------------------------------------------------------------------------------------------
namespace {

Jit g_jit;
bool g_jit_ok = false;
u32 g_pending_off = 0, g_pending_end = 0;

}  // namespace

extern "C" bool manta_jit_alloc(u32 size, u8** rw, u8** rx) {
    if (g_jit_ok) return false;
    if (R_FAILED(jitCreate(&g_jit, size))) return false;
    g_jit_ok = true;
    g_pending_off = g_pending_end = 0;
    *rw = (u8*)jitGetRwAddr(&g_jit);
    *rx = (u8*)jitGetRxAddr(&g_jit);
    return *rw && *rx;
}

extern "C" void manta_jit_publish(u32 offset, u32 size) {
    if (!g_jit_ok || !size) return;
    u8* rw = (u8*)jitGetRwAddr(&g_jit);
    u8* rx = (u8*)jitGetRxAddr(&g_jit);
    armDCacheFlush(rw + offset, size);
    if (g_jit.type == JitType_CodeMemory) {
        // RW and RX are separate mappings that stay valid at the same time.
        armICacheInvalidate(rx + offset, size);
    } else {
        // JitType_SetProcessMemoryPermission: the RX alias is only mapped while
        // the buffer is in the executable state; remember what to invalidate.
        if (g_pending_end == g_pending_off) {
            g_pending_off = offset;
            g_pending_end = offset + size;
        } else {
            g_pending_off = std::min(g_pending_off, offset);
            g_pending_end = std::max(g_pending_end, offset + size);
        }
    }
}

extern "C" void manta_jit_writable(bool writable) {
    if (!g_jit_ok) return;
    if (g_jit.type != JitType_SetProcessMemoryPermission) return;
    if (writable) {
        jitTransitionToWritable(&g_jit);
    } else {
        if (R_SUCCEEDED(jitTransitionToExecutable(&g_jit)) && g_pending_end > g_pending_off) {
            u8* rx = (u8*)jitGetRxAddr(&g_jit);
            armICacheInvalidate(rx + g_pending_off, g_pending_end - g_pending_off);
        }
        g_pending_off = g_pending_end = 0;
    }
}

// ---------------------------------------------------------------------------------------------
// Framebuffer / UI drawing
// ---------------------------------------------------------------------------------------------
namespace {

constexpr int kFbW = 1280;
constexpr int kFbH = 720;
constexpr int kListX = 48;
constexpr int kListW = kFbW - 96;
constexpr int kListY = 176;
constexpr int kRowH = 42;
constexpr int kVisibleRows = 10;

Framebuffer g_fb;
bool g_fb_open = false;
int g_fb_w = kFbW, g_fb_h = kFbH;  // current framebuffer size (the menu always uses 1280x720)

constexpr const char* kSettingsPath = "sdmc:/manta/settings.ini";
frontend::Settings g_settings;
frontend::Scaler g_scaler;
SwitchGlRenderer g_gl;
int g_fps = 0;

void close_framebuffer() {
    if (!g_fb_open) return;
    framebufferClose(&g_fb);
    g_fb_open = false;
}

bool open_framebuffer(int w, int h) {
    close_framebuffer();
    if (R_FAILED(framebufferCreate(&g_fb, nwindowGetDefault(), (u32)w, (u32)h, PIXEL_FORMAT_RGBA_8888, 2))) return false;
    g_fb_open = true;
    framebufferMakeLinear(&g_fb);
    g_fb_w = w;
    g_fb_h = h;
    return true;
}

inline u32 rgba(u32 r, u32 g, u32 b, u32 a = 0xFF) {
    return r | (g << 8) | (b << 16) | (a << 24);
}

const u32 kColBg = rgba(14, 16, 26);
const u32 kColText = rgba(230, 234, 242);
const u32 kColDim = rgba(150, 158, 176);
const u32 kColAccent = rgba(90, 200, 255);
const u32 kColAccentDim = rgba(40, 80, 120);
const u32 kColSelected = rgba(40, 92, 150);
const u32 kColGreen = rgba(110, 220, 140);
const u32 kColWarn = rgba(255, 190, 80);
const u32 kColErr = rgba(255, 110, 110);

void fill_rect(u32* px, u32 stride, int x, int y, int w, int h, u32 color) {
    int x0 = std::max(0, x), x1 = std::min(kFbW, x + w);
    int y0 = std::max(0, y), y1 = std::min(kFbH, y + h);
    if (x1 <= x0) return;
    for (int yy = y0; yy < y1; yy++) {
        std::fill(px + (size_t)yy * stride + x0, px + (size_t)yy * stride + x1, color);
    }
}

int text_width(const std::string& s, int scale) {
    return (int)s.size() * 8 * scale;
}

void draw_text(u32* px, u32 stride, int x, int y, const std::string& s, u32 color, int scale = 1) {
    for (size_t i = 0; i < s.size(); i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 32 || c > 126) c = '?';
        int gx = x + (int)i * 8 * scale;
        for (int row = 0; row < 8; row++) {
            unsigned char bits = kFont8x8[c][row];
            if (!bits) continue;
            for (int col = 0; col < 8; col++) {
                if (!(bits & (1u << col))) continue;
                int xx = gx + col * scale;
                int yy = y + row * scale;
                if (xx < 0 || yy < 0 || xx + scale > kFbW || yy + scale > kFbH) continue;
                for (int sy = 0; sy < scale; sy++) {
                    u32* dst = px + (size_t)(yy + sy) * stride + xx;
                    for (int sx = 0; sx < scale; sx++) dst[sx] = color;
                }
            }
        }
    }
}

void draw_text_centered(u32* px, u32 stride, int y, const std::string& s, u32 color, int scale = 1) {
    int x = (kFbW - text_width(s, scale)) / 2;
    draw_text(px, stride, x, y, s, color, scale);
}

std::string fit_text(const std::string& s, size_t max_chars) {
    if (s.size() <= max_chars) return s;
    if (max_chars <= 3) return s.substr(0, max_chars);
    return s.substr(0, max_chars - 3) + "...";
}

void draw_text_right(u32* px, u32 stride, int right_x, int y, const std::string& s, u32 color, int scale = 1) {
    draw_text(px, stride, right_x - text_width(s, scale), y, s, color, scale);
}

std::string strf(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    return std::string(buf);
}

// ---------------------------------------------------------------------------------------------
// Game list / file loading
// ---------------------------------------------------------------------------------------------
enum class GameKind { kElf, kIso, kDir };

struct GameEntry {
    std::string name;   // display name
    std::string path;   // "sdmc:/manta/games/..."
    GameKind kind;
};

bool read_file(const std::string& path, std::vector<u8>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    f.seekg(0, std::ios::end);
    std::streamoff n = f.tellg();
    if (n < 0) return false;
    f.seekg(0, std::ios::beg);
    out.resize((size_t)n);
    if (n && !f.read((char*)out.data(), n)) return false;
    return true;
}

std::string upper(std::string s) {
    for (auto& c : s) c = (char)std::toupper((unsigned char)c);
    return s;
}

bool ends_with_ci(const std::string& s, const char* ext) {
    size_t n = std::strlen(ext);
    if (s.size() < n) return false;
    for (size_t i = 0; i < n; i++) {
        if (std::toupper((unsigned char)s[s.size() - n + i]) != std::toupper((unsigned char)ext[i]))
            return false;
    }
    return true;
}

bool sd_available() {
    DIR* d = opendir("sdmc:/");
    if (!d) return false;
    closedir(d);
    return true;
}

void scan_games(std::vector<GameEntry>& out) {
    out.clear();
    DIR* d = opendir("sdmc:/manta/games");
    if (!d) return;
    while (struct dirent* e = readdir(d)) {
        std::string n = e->d_name;
        if (n.empty() || n == "." || n == "..") continue;
        std::string p = "sdmc:/manta/games/" + n;
        struct stat st;
        if (stat(p.c_str(), &st) != 0) continue;
        if (S_ISDIR(st.st_mode)) {
            DirDisc dd;
            dd.root = p;
            if (dd.exists("SYSTEM.CNF")) {
                out.push_back({n + "/", p, GameKind::kDir});
                continue;
            }
            // Some archives unpack into <game>/<disc>/SYSTEM.CNF; accept one wrapper level.
            DIR* sub = opendir(p.c_str());
            if (!sub) continue;
            while (struct dirent* se = readdir(sub)) {
                std::string sn = se->d_name;
                if (sn.empty() || sn == "." || sn == "..") continue;
                std::string sp = p + "/" + sn;
                struct stat ss;
                if (stat(sp.c_str(), &ss) != 0 || !S_ISDIR(ss.st_mode)) continue;
                DirDisc nested;
                nested.root = sp;
                if (nested.exists("SYSTEM.CNF"))
                    out.push_back({n + "/" + sn + "/", sp, GameKind::kDir});
            }
            closedir(sub);
        } else if (ends_with_ci(n, ".elf")) {
            out.push_back({n, p, GameKind::kElf});
        } else if (ends_with_ci(n, ".iso") || ends_with_ci(n, ".img") || ends_with_ci(n, ".bin")) {
            out.push_back({n, p, GameKind::kIso});
        }
    }
    closedir(d);
    std::sort(out.begin(), out.end(), [](const GameEntry& a, const GameEntry& b) {
        return upper(a.name) < upper(b.name);
    });
}

void write_guest_argv(System& sys, const std::vector<std::string>& args, u32 ptr_table, u32 str_area) {
    u32 sp = str_area;
    for (size_t i = 0; i < args.size() && i < 16; i++) {
        sys.bus.write32(ptr_table + (u32)i * 4, sp);
        for (size_t k = 0; k <= args[i].size(); k++) {
            sys.bus.write8(sp + (u32)k, k < args[i].size() ? (u8)args[i][k] : 0);
        }
        sp += (u32)args[i].size() + 1;
        sp = (sp + 3) & ~3u;
        if (sp > str_area + 0x7000) break;
    }
}

void save_log(const System& sys) {
    std::ofstream f("sdmc:/manta/manta.log", std::ios::binary | std::ios::trunc);
    if (!f) return;
    f.write(sys.log.data(), (std::streamsize)sys.log.size());
    if (sys.log.empty() || sys.log.back() != '\n') f.put('\n');
}

std::string last_log_line(const std::string& log) {
    size_t end = log.size();
    while (end > 0 && (log[end - 1] == '\n' || log[end - 1] == '\r' || log[end - 1] == ' ')) end--;
    if (end == 0) return {};
    size_t start = log.rfind('\n', end - 1);
    start = (start == std::string::npos) ? 0 : start + 1;
    return log.substr(start, end - start);
}

// ---------------------------------------------------------------------------------------------
// Presentation and applet / pacing helpers
// ---------------------------------------------------------------------------------------------
u64 g_next_frame_tick = 0;

bool applet_check() {
    static u64 next_check = 0;
    u64 now = svcGetSystemTick();
    if (now < next_check) return true;
    next_check = now + 19200000ULL / 60ULL;
    return appletMainLoop();
}

void pace_frame() {
    const u64 frame_ticks = 19200000ULL / 60ULL;
    u64 now = svcGetSystemTick();
    if (g_next_frame_tick == 0 || now > g_next_frame_tick + frame_ticks * 3ULL) g_next_frame_tick = now;
    if (now < g_next_frame_tick) {
        u64 ns = (g_next_frame_tick - now) * 1000ULL / 19200ULL;
        if (ns > 0) svcSleepThread((s64)ns);
    }
    g_next_frame_tick += frame_ticks;
}

void present_frame(System& sys, bool use_gl) {
    const Gs& gs = sys.gs;
    const bool has_picture = gs.out_w > 0 && gs.out_h > 0 && gs.out.size() >= (size_t)gs.out_w * gs.out_h;
    if (use_gl) {
        g_gl.present(has_picture ? gs.out.data() : nullptr, has_picture ? gs.out_w : 0, has_picture ? gs.out_h : 0,
                     g_settings.aspect, g_settings.filter, g_fps, g_settings.show_fps);
        return;
    }
    if (!g_fb_open) return;
    u32 stride_bytes = 0;
    u32* fb = (u32*)framebufferBegin(&g_fb, &stride_bytes);
    if (!fb) return;
    const u32 stride = stride_bytes / 4;
    if (!has_picture) {
        std::fill(fb, fb + (size_t)stride * g_fb_h, rgba(0, 0, 0));
    } else {
        // The scaler overwrites the whole picture area every frame, so only the letterbox /
        // pillarbox bars need clearing instead of the full 1280x720 surface.
        const frontend::Rect r = frontend::fit_picture(g_fb_w, g_fb_h, g_settings.aspect);
        if (r.y > 0) std::fill(fb, fb + (size_t)stride * r.y, 0u);
        if (r.y + r.h < g_fb_h)
            std::fill(fb + (size_t)(r.y + r.h) * stride, fb + (size_t)stride * g_fb_h, 0u);
        if (r.x > 0 || r.x + r.w < g_fb_w) {
            for (int y = r.y; y < r.y + r.h; y++) {
                u32* row = fb + (size_t)y * stride;
                if (r.x > 0) std::fill(row, row + r.x, 0u);
                if (r.x + r.w < g_fb_w) std::fill(row + r.x + r.w, row + stride, 0u);
            }
        }
        g_scaler.run(gs.out.data(), gs.out_w, gs.out_h, fb + (size_t)r.y * stride + r.x, stride, r.w, r.h,
                     g_settings.filter, true);
    }
    if (g_settings.show_fps) {
        char text[24];
        std::snprintf(text, sizeof(text), "%d fps", g_fps);
        draw_text(fb, stride, 8, 8, text, kColGreen, 2);
    }
    framebufferEnd(&g_fb);
}

// ---------------------------------------------------------------------------------------------
// Running a guest program
// ---------------------------------------------------------------------------------------------
// Face buttons: by position B (bottom) is Cross; by letter A is Cross.
void update_guest_pad(System& sys, const PadState* pad) {
    static const struct { u64 host; u16 guest; } kMap[] = {
        {HidNpadButton_Minus, 0x0001}, {HidNpadButton_StickL, 0x0002},
        {HidNpadButton_StickR, 0x0004}, {HidNpadButton_Plus, 0x0008},
        {HidNpadButton_Up, 0x0010},    {HidNpadButton_Right, 0x0020},
        {HidNpadButton_Down, 0x0040},  {HidNpadButton_Left, 0x0080},
        {HidNpadButton_ZL, 0x0100},    {HidNpadButton_ZR, 0x0200},
        {HidNpadButton_L, 0x0400},     {HidNpadButton_R, 0x0800},
        {HidNpadButton_X, 0x1000},     {HidNpadButton_A, 0x2000},
        {HidNpadButton_B, 0x4000},     {HidNpadButton_Y, 0x8000},
    };
    u64 held = padGetButtons(pad);
    if (g_settings.layout == frontend::kLayoutLetters) {
        const u64 face = HidNpadButton_A | HidNpadButton_B | HidNpadButton_X | HidNpadButton_Y;
        u64 swapped = held & ~face;
        if (held & HidNpadButton_A) swapped |= HidNpadButton_B;
        if (held & HidNpadButton_B) swapped |= HidNpadButton_A;
        if (held & HidNpadButton_X) swapped |= HidNpadButton_Y;
        if (held & HidNpadButton_Y) swapped |= HidNpadButton_X;
        held = swapped;
    }
    u16 buttons = 0;
    for (const auto& m : kMap)
        if (held & m.host) buttons |= m.guest;
    sys.pad.buttons = buttons;

    // Analog sticks: libnx reports -32767..32767 with +Y up; the DualShock uses 0..255
    // with +Y down. A small dead zone keeps resting sticks centred at 0x80.
    auto axis = [](s32 v) {
        if (v > -1200 && v < 1200) v = 0;
        return (u8)std::clamp((v + 32768) >> 8, 0, 255);
    };
    const HidAnalogStickState l = padGetStickPos(pad, 0), r = padGetStickPos(pad, 1);
    sys.pad.lx = axis(l.x);
    sys.pad.ly = axis(-l.y);
    sys.pad.rx = axis(r.x);
    sys.pad.ry = axis(-r.y);
}

// Real-time stereo 48 kHz 16-bit PCM audio output via libnx audout.
struct SwitchAudioOut {
    static constexpr size_t kNumBufs = 4;
    static constexpr size_t kChunkFrames = 1024;
    static constexpr size_t kChunkBytes = kChunkFrames * 4;
    static constexpr size_t kAlignedBytes = (kChunkBytes + 0xFFFu) & ~size_t(0xFFFu);

    bool active = false;
    AudioOutBuffer bufs[kNumBufs]{};
    u8* mem[kNumBufs]{};
    bool queued[kNumBufs]{};
    s16 accum[kChunkFrames * 2]{};
    size_t accum_frames = 0;

    bool open() {
        if (R_FAILED(audoutInitialize())) return false;
        if (R_FAILED(audoutStartAudioOut())) { audoutExit(); return false; }
        for (size_t i = 0; i < kNumBufs; ++i) {
            mem[i] = (u8*)aligned_alloc(0x1000, kAlignedBytes);
            if (!mem[i]) { close(); return false; }
            std::memset(mem[i], 0, kAlignedBytes);
            bufs[i].next = nullptr;
            bufs[i].buffer = mem[i];
            bufs[i].buffer_size = kAlignedBytes;
            bufs[i].data_size = kChunkBytes;
            bufs[i].data_offset = 0;
            queued[i] = false;
        }
        accum_frames = 0;
        active = true;
        return true;
    }
    void reap() {
        AudioOutBuffer* rel = nullptr;
        u32 count = 0;
        if (R_SUCCEEDED(audoutGetReleasedAudioOutBuffer(&rel, &count))) {
            while (rel) {
                for (size_t i = 0; i < kNumBufs; ++i) {
                    if (rel == &bufs[i]) { queued[i] = false; break; }
                }
                rel = rel->next;
            }
        }
    }
    void push(const s16* pcm, size_t frames) {
        if (!active || !pcm || !frames) return;
        reap();
        size_t pos = 0;
        while (pos < frames) {
            const size_t n = std::min(frames - pos, kChunkFrames - accum_frames);
            std::memcpy(accum + accum_frames * 2, pcm + pos * 2, n * 4);
            accum_frames += n;
            pos += n;
            if (accum_frames == kChunkFrames) {
                accum_frames = 0;
                reap();
                for (size_t i = 0; i < kNumBufs; ++i) {
                    if (!queued[i]) {
                        std::memcpy(mem[i], accum, kChunkBytes);
                        if (R_SUCCEEDED(audoutAppendAudioOutBuffer(&bufs[i]))) queued[i] = true;
                        break;
                    }
                }
            }
        }
    }
    void close() {
        if (active) {
            audoutStopAudioOut();
            audoutExit();
            active = false;
        }
        for (size_t i = 0; i < kNumBufs; ++i) {
            if (mem[i]) { std::free(mem[i]); mem[i] = nullptr; }
            queued[i] = false;
        }
    }
    ~SwitchAudioOut() { close(); }
};

void run_game(const GameEntry& game, PadState* pad, bool jit_ok, u32 jit_size_mb, std::string& status_out,
              bool use_gl, const std::string& gl_error) {
    auto sys_holder = std::make_unique<System>();
    System& sys = *sys_holder;
    sys.pad.skip_movies = g_settings.skip_movies;
    // Memory-card persistence on the SD card: sdmc:/manta/saves/mc0.mcs.
    {
        constexpr const char* kSaveFile = "sdmc:/manta/saves/mc0.mcs";
        sys.memcard.loader = [](std::vector<u8>& out) { return read_file("sdmc:/manta/saves/mc0.mcs", out); };
        sys.memcard.saver = [](const std::vector<u8>& bytes) {
            std::ofstream f(kSaveFile, std::ios::binary | std::ios::trunc);
            if (!f) return;
            if (!bytes.empty()) f.write((const char*)bytes.data(), (std::streamsize)bytes.size());
            f.flush();
        };
    }
    IsoImage iso;
    iso.set_log([&sys](const std::string& line) { sys.log += line; });
    DirDisc dir;
    std::vector<u8> elf_data;
    std::string argv0;

    auto fail = [&](const std::string& msg) {
        sys.logf("[manta] %s\n", msg.c_str());
        save_log(sys);
        status_out = "Load failed: " + (msg.empty() ? last_log_line(sys.log) : msg) + " (see sdmc:/manta/manta.log)";
    };

    if (game.kind == GameKind::kIso) {
        if (!iso.open(game.path)) { fail("ISO error: " + iso.error()); return; }
        std::string boot = iso.boot_elf_path();
        if (boot.empty()) {
            fail("cannot boot from ISO: " +
                 (iso.error().empty() ? std::string("no boot path in SYSTEM.CNF") : iso.error()));
            return;
        }
        if (!iso.load_file(boot, elf_data)) {
            fail("cannot load " + boot + " from ISO: " + iso.error());
            return;
        }
        argv0 = boot;
        sys.file_loader = [&iso](const std::string& p, std::vector<u8>& out) { return iso.load_file(p, out); };
        sys.file_range_loader = [&iso](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
            return iso.load_file_range(p, off, size, out);
        };
        sys.file_size_loader = [&iso](const std::string& p, u64& out) {
            return iso.file_size(p, out);
        };
    } else if (game.kind == GameKind::kDir) {
        dir.root = game.path;
        std::string boot = dir.boot_path();
        if (boot.empty()) { fail("SYSTEM.CNF has no BOOT2 entry"); return; }
        if (!dir.read(boot, elf_data)) { fail("cannot load " + boot); return; }
        argv0 = boot;
        sys.file_loader = [&dir](const std::string& p, std::vector<u8>& out) { return dir.read(p, out); };
        sys.file_range_loader = [&dir](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
            return dir.read_range(p, off, size, out);
        };
        sys.file_size_loader = [&dir](const std::string& p, u64& out) {
            return dir.file_size(p, out);
        };
    } else {
        if (!read_file(game.path, elf_data)) { fail("cannot read " + game.path); return; }
        argv0 = game.name;
    }

    u32 entry = 0, gp = 0;
    if (!elf_load_image(sys, elf_data.data(), elf_data.size(), entry, gp)) {
        save_log(sys);
        status_out = "Load failed: " + last_log_line(sys.log) + " (see sdmc:/manta/manta.log)";
        return;
    }
    elf_data.clear();
    elf_data.shrink_to_fit();

    std::vector<std::string> args;
    args.push_back(argv0);
    const u32 kArgvTable = 0x00018000u;
    const u32 kArgvStrings = 0x00019000u;
    write_guest_argv(sys, args, kArgvTable, kArgvStrings);
    sys.exec_ps2(entry, gp, (int)args.size(), kArgvTable);
    ee_jit_reset();
    g_next_frame_tick = 0;

    SwitchAudioOut sw_audio;
    if (sw_audio.open()) {
        audio::set_sink([&sw_audio](const s16* pcm, size_t frames) { sw_audio.push(pcm, frames); });
    }

    sys.logf("[manta] starting %s: pc=%08x gp=%08x jit=%s (%u MB)\n", game.name.c_str(), entry, gp,
             jit_ok ? "on" : "off (interpreter)", jit_size_mb);
    if (use_gl)
        sys.logf("[manta] renderer: OpenGL ES (EGL), surface %dx%d\n", g_gl.width(), g_gl.height());
    else if (!gl_error.empty())
        sys.logf("[manta] renderer: software (OpenGL ES failed: %s)\n", gl_error.c_str());
    else
        sys.logf("[manta] renderer: software\n");

    // Take the first input sample before the guest starts polling PADMAN buffers.
    padUpdate(pad);
    update_guest_pad(sys, pad);
    bool pad_connected = padIsConnected(pad);
    sys.logf("[manta] pad %s; face buttons: %s\n", pad_connected ? "connected" : "not connected",
             g_settings.layout == frontend::kLayoutLetters ? "A=Cross (confirm), B=Circle (cancel)"
                                                           : "B=Cross (confirm), A=Circle (cancel)");

    const u64 t0 = svcGetSystemTick();
    u64 last_frame = ~0ull;
    u64 next_log_tick = t0;
    bool user_stop = false;
    u64 fps_tick = t0;
    int fps_frames = 0;
    g_fps = 0;
    // Append only newly produced log bytes every 5 s instead of rewriting the whole buffer.
    size_t log_flushed = 0;
    auto flush_log = [&]() {
        if (sys.log.size() == log_flushed) return;
        std::ios::openmode mode = std::ios::binary | std::ios::trunc;
        size_t off = 0;
        if (sys.log.size() > log_flushed) {
            mode = std::ios::binary | std::ios::app;
            off = log_flushed;
        }
        std::ofstream f("sdmc:/manta/manta.log", mode);
        if (!f) return;
        f.write(sys.log.data() + off, (std::streamsize)(sys.log.size() - off));
        log_flushed = sys.log.size();
    };
    save_log(sys);
    log_flushed = sys.log.size();

    // Input and system events are polled at 250 Hz; polling on every 16K-instruction slice
    // only adds HID/NV service overhead and steals frame time.
    constexpr u64 kPadPollTicks = 19200000ULL / 250ULL;
    u64 next_pad_tick = t0;
    // Plus alone is the guest START button; Plus + Minus returns to the menu.
    constexpr u64 kQuitChord = HidNpadButton_Plus | HidNpadButton_Minus;
    while (true) {
        if (!applet_check()) { user_stop = true; break; }
        u64 now = svcGetSystemTick();
        if (now >= next_pad_tick) {
            next_pad_tick = now + kPadPollTicks;
            padUpdate(pad);
            const bool connected = padIsConnected(pad);
            if (connected != pad_connected) {
                pad_connected = connected;
                sys.logf("[manta] pad %s\n", connected ? "connected" : "disconnected");
            }
            if ((padGetButtons(pad) & kQuitChord) == kQuitChord) { user_stop = true; break; }
            update_guest_pad(sys, pad);
        }
        // Flush the log every 5 s so a crash or a forced exit still leaves diagnostics.
        if (now >= next_log_tick) {
            flush_log();
            next_log_tick = now + 19200000ULL * 5ULL;
        }

        sys.run_slice();
        if (sys.exit_requested || sys.halt_cpu) break;

        const bool new_vblank = sys.gs.frame_count != last_frame;
        if (new_vblank) {
            last_frame = sys.gs.frame_count;
            fps_frames++;
            const u64 now = svcGetSystemTick();
            if (now - fps_tick >= 19200000ULL) {
                g_fps = (int)((u64)fps_frames * 19200000ULL / (now - fps_tick));
                fps_frames = 0;
                fps_tick = now;
            }
        }

        if ((new_vblank || (sys.idle && !sys.in_irq)) && sys.gs.frame_dirty) {
            sys.gs_present();
            present_frame(sys, use_gl);
            if (g_settings.frame_limit) pace_frame();
        } else if (sys.idle && !sys.in_irq) {
            svcSleepThread(500000ULL);  // 0.5 ms: waiting for the next interrupt
        }
    }
    audio::set_sink(nullptr);
    sw_audio.close();
    const u64 t1 = svcGetSystemTick();
    const double secs = t1 > t0 ? (double)(t1 - t0) / 19200000.0 : 0.0;

    if (user_stop && !sys.exit_requested && !sys.halt_cpu) {
        status_out = strf("%s: stopped (+ and -) | %llu frames | %.2fs", game.name.c_str(),
                          (unsigned long long)sys.gs.frame_count, secs);
    } else if (sys.exit_requested) {
        status_out = strf("%s: exit %d | %llu frames | %llu insns | %.2fs | JIT %u blocks",
                          game.name.c_str(), sys.exit_code, (unsigned long long)sys.gs.frame_count,
                          (unsigned long long)sys.insns_run, secs, ee_jit_issued_count());
    } else {
        status_out = strf("%s: halted without Exit (deadlock? see sdmc:/manta/manta.log)", game.name.c_str());
    }
    sys.logf("[manta] %s\n", status_out.c_str());
    save_log(sys);
}

// ---------------------------------------------------------------------------------------------
// Menu
// ---------------------------------------------------------------------------------------------
void draw_menu(u32* px, u32 stride, const std::vector<GameEntry>& games, int sel, int scroll,
               const std::string& status, bool jit_ok, u32 jit_size_mb) {
    std::fill(px, px + (size_t)stride * kFbH, kColBg);

    // Header
    draw_text(px, stride, kListX, 32, "MANTA", kColAccent, 4);
    draw_text(px, stride, kListX + 5 * 8 * 4 + 18, 48, std::string("v") + MANTA_VERSION, kColDim, 2);
    draw_text(px, stride, kListX, 78, "PS2 static recompilation runtime for Nintendo Switch", kColText, 1);
    if (jit_ok) {
        draw_text_right(px, stride, kFbW - kListX, 48, strf("JIT: AArch64 recompiler, %u MB code cache", jit_size_mb),
                        kColGreen, 1);
    } else {
        draw_text_right(px, stride, kFbW - kListX, 48, "JIT unavailable: interpreter mode", kColWarn, 1);
    }
    fill_rect(px, stride, 0, 108, kFbW, 2, kColAccentDim);

    // List header
    draw_text(px, stride, kListX, 126, "GAMES  sdmc:/manta/games", kColDim, 2);
    draw_text_right(px, stride, kFbW - kListX, 130, strf("%u item%s", (unsigned)games.size(), games.size() == 1 ? "" : "s"),
                    kColDim, 1);

    if (games.empty()) {
        draw_text_centered(px, stride, 260, "No games found", kColText, 3);
        draw_text_centered(px, stride, 320, "Copy .elf homebrew, disc images (.iso/.img/.bin) or extracted folders", kColDim, 2);
        draw_text_centered(px, stride, 350, "(folders containing SYSTEM.CNF) into sdmc:/manta/games/", kColDim, 2);
        draw_text_centered(px, stride, 396, "Then press Y to rescan.", kColAccent, 2);
    } else {
        const int total = (int)games.size();
        for (int row = 0; row < kVisibleRows; row++) {
            int idx = scroll + row;
            if (idx >= total) break;
            const GameEntry& g = games[(size_t)idx];
            int box_y = kListY + row * kRowH;
            int ty = box_y + 11;
            if (idx == sel) {
                fill_rect(px, stride, kListX, box_y, kListW, 38, kColSelected);
                fill_rect(px, stride, kListX, box_y, 6, 38, kColAccent);
            }
            draw_text(px, stride, kListX + 20, box_y + 15, strf("%02d", idx + 1),
                      idx == sel ? kColAccent : kColDim, 1);
            draw_text(px, stride, kListX + 64, ty, fit_text(g.name, 56), idx == sel ? kColText : rgba(205, 212, 224), 2);
            const char* tag = g.kind == GameKind::kElf ? "ELF" : (g.kind == GameKind::kIso ? "ISO" : "DIR");
            draw_text_right(px, stride, kFbW - kListX - 24, ty, tag, idx == sel ? kColAccent : kColDim, 2);
        }
        if (total > kVisibleRows) {
            const int track_x = kFbW - kListX - 12;
            const int track_h = kVisibleRows * kRowH - 4;
            fill_rect(px, stride, track_x, kListY, 5, track_h, rgba(40, 46, 64));
            int thumb_h = std::max(24, track_h * kVisibleRows / total);
            int thumb_y = kListY + (track_h - thumb_h) * scroll / std::max(1, total - kVisibleRows);
            fill_rect(px, stride, track_x, thumb_y, 5, thumb_h, kColAccent);
        }
    }

    // Footer
    fill_rect(px, stride, 0, 620, kFbW, 2, kColAccentDim);
    draw_text(px, stride, kListX, 634, "D-Pad: Select   A: Run   X: Settings   Y: Rescan   +: Exit", kColAccent, 2);
    u32 status_color = kColDim;
    if (status.find("failed") != std::string::npos || status.find("halted") != std::string::npos)
        status_color = kColErr;
    else if (!status.empty() && status != "Ready.")
        status_color = kColText;
    draw_text(px, stride, kListX, 674, fit_text(status, 74), status_color, 2);
}

void render_menu(const std::vector<GameEntry>& games, int sel, int scroll, const std::string& status,
                 bool jit_ok, u32 jit_size_mb) {
    u32 stride_bytes = 0;
    u32* fb = (u32*)framebufferBegin(&g_fb, &stride_bytes);
    if (!fb) return;
    draw_menu(fb, stride_bytes / 4, games, sel, scroll, status, jit_ok, jit_size_mb);
    framebufferEnd(&g_fb);
}

// ---------------------------------------------------------------------------------------------
// Settings screen
// ---------------------------------------------------------------------------------------------
constexpr int kSettingRows = 8;

void draw_settings(int sel) {
    u32 stride_bytes = 0;
    u32* px = (u32*)framebufferBegin(&g_fb, &stride_bytes);
    if (!px) return;
    const u32 stride = stride_bytes / 4;
    const auto& s = g_settings;
    const std::string rows[kSettingRows][2] = {
        {"Output resolution", s.height >= 1080 ? "1920 x 1080" : "1280 x 720"},
        {"Aspect ratio", frontend::kAspectNames[s.aspect]},
        {"Scaling", frontend::kFilterNames[s.filter]},
        {"Renderer", frontend::kRendererNames[s.renderer]},
        {"Face buttons", frontend::kLayoutNames[s.layout]},
        {"Limit to 60 fps", s.frame_limit ? "On" : "Off"},
        {"Show fps", s.show_fps ? "On" : "Off"},
        {"Skip movies", s.skip_movies ? "On" : "Off"},
    };
    std::fill(px, px + (size_t)stride * kFbH, kColBg);
    draw_text(px, stride, kListX, 32, "SETTINGS", kColAccent, 4);
    fill_rect(px, stride, 0, 108, kFbW, 2, kColAccentDim);
    for (int i = 0; i < kSettingRows; i++) {
        const int y = kListY + i * 56;
        if (i == sel) {
            fill_rect(px, stride, kListX, y, kListW, 48, kColSelected);
            fill_rect(px, stride, kListX, y, 6, 48, kColAccent);
        }
        draw_text(px, stride, kListX + 24, y + 16, rows[i][0], kColText, 2);
        draw_text_right(px, stride, kFbW - kListX - 24, y + 16, "< " + rows[i][1] + " >", i == sel ? kColAccent : kColDim, 2);
    }
    fill_rect(px, stride, 0, 620, kFbW, 2, kColAccentDim);
    draw_text(px, stride, kListX, 634, "Up/Down: Select   Left/Right: Change   B: Save and return", kColAccent, 2);
    framebufferEnd(&g_fb);
}

// Returns the status line for the game list.
std::string run_settings(PadState* pad) {
    int sel = 0;
    draw_settings(sel);
    while (appletMainLoop()) {
        padUpdate(pad);
        const u64 down = padGetButtonsDown(pad);
        if (down & (HidNpadButton_B | HidNpadButton_X)) break;
        if (down & HidNpadButton_Down) sel = (sel + 1) % kSettingRows;
        if (down & HidNpadButton_Up) sel = (sel + kSettingRows - 1) % kSettingRows;
        const int step = (down & (HidNpadButton_Right | HidNpadButton_A)) ? 1 : ((down & HidNpadButton_Left) ? -1 : 0);
        if (step) {
            auto& s = g_settings;
            auto cycle = [step](int& v, int n) { v = (v + step + n) % n; };
            switch (sel) {
                case 0: {
                    const bool full_hd = s.height < 1080;
                    s.width = full_hd ? 1920 : 1280;
                    s.height = full_hd ? 1080 : 720;
                    break;
                }
                case 1: cycle(s.aspect, frontend::kAspectCount); break;
                case 2: cycle(s.filter, frontend::kFilterCount); break;
                case 3: cycle(s.renderer, frontend::kRendererCount); break;
                case 4: cycle(s.layout, frontend::kLayoutCount); break;
                case 5: s.frame_limit = !s.frame_limit; break;
                case 6: s.show_fps = !s.show_fps; break;
                default: s.skip_movies = !s.skip_movies; break;
            }
        }
        if (down) draw_settings(sel);
        svcSleepThread(4000000ULL);
    }
    return g_settings.save(kSettingsPath) ? "Settings saved." : "Saving settings failed: cannot write sdmc:/manta/settings.ini";
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------------------------
int main(int argc, char** argv) {
    (void)argc;
    (void)argv;

    // libnx already initializes fsp-srv and mounts the SD card as "sdmc:" before main()
    // (see __libnx_init). Calling fsdevMountSdmc() again fails because the device is
    // already mounted, so only check that the pre-mounted filesystem is usable.
    mkdir("sdmc:/manta", 0777);        // EEXIST is fine
    mkdir("sdmc:/manta/games", 0777);
    mkdir("sdmc:/manta/saves", 0777);
    const bool fs_mounted = sd_available();

    g_settings.load(kSettingsPath);
    if (!open_framebuffer(kFbW, kFbH)) return 0;

    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    PadState pad;
    // Accept any controller slot (handheld, Player 1 and other assigned IDs), not only
    // No1/Handheld: some controllers enumerate as a different player after hbmenu.
    padInitializeAny(&pad);

    constexpr u32 kJitSizeMb = 16;
    const bool jit_ok = ee_jit_init(kJitSizeMb << 20);

    std::vector<GameEntry> games;
    if (fs_mounted) scan_games(games);

    int sel = 0, scroll = 0;
    std::string status = fs_mounted ? "Ready. Select a game and press A."
                                    : "SD card mount failed: sdmc:/ is not available.";
    bool dirty = true;

    while (appletMainLoop()) {
        padUpdate(&pad);
        u64 down = padGetButtonsDown(&pad);
        // Ignore Plus while Minus is held: that chord has just left a running game.
        if ((down & HidNpadButton_Plus) && !(padGetButtons(&pad) & HidNpadButton_Minus)) break;

        if (down & HidNpadButton_Y) {
            if (fs_mounted) {
                scan_games(games);
                if (sel >= (int)games.size()) sel = (int)games.size() - 1;
                if (sel < 0) sel = 0;
                scroll = std::min(scroll, std::max(0, sel));
                status = games.empty() ? "Rescanned: no games found in sdmc:/manta/games/." : "Rescanned.";
            }
            dirty = true;
        }

        if (down & HidNpadButton_X) {
            status = run_settings(&pad);
            dirty = true;
        }

        if (!games.empty()) {
            if (down & HidNpadButton_Down) {
                sel = (sel + 1) % (int)games.size();
                dirty = true;
            }
            if (down & HidNpadButton_Up) {
                sel = (sel + (int)games.size() - 1) % (int)games.size();
                dirty = true;
            }
            if ((down & HidNpadButton_A) && (down & HidNpadButton_B) == 0) {
                // Make sure the selection is on screen, then launch.
                std::string result;
                const bool full_hd = g_settings.height >= 1080;
                const int gw = full_hd ? 1920 : kFbW;
                const int gh = full_hd ? 1080 : kFbH;
                bool use_gl = false;
                std::string gl_error;
                if (g_settings.renderer == frontend::kRendererOpenGL) {
                    // EGL takes over the default NWindow while the game runs; release the
                    // menu framebuffer's buffers first, then size the window for the game.
                    close_framebuffer();
                    nwindowSetDimensions(nwindowGetDefault(), (u32)gw, (u32)gh);
                    if (g_gl.init()) {
                        use_gl = true;
                    } else {
                        gl_error = g_gl.error();
                        g_gl.shutdown();
                    }
                }
                if (!use_gl && !open_framebuffer(gw, gh)) open_framebuffer(kFbW, kFbH);
                run_game(games[(size_t)sel], &pad, jit_ok, kJitSizeMb, result, use_gl, gl_error);
                if (use_gl) g_gl.shutdown();
                if (!g_fb_open || g_fb_w != kFbW || g_fb_h != kFbH) open_framebuffer(kFbW, kFbH);
                status = result;
                dirty = true;
            }
        }

        if (sel < scroll) scroll = sel;
        if (sel >= scroll + kVisibleRows) scroll = sel - kVisibleRows + 1;
        if (scroll < 0) scroll = 0;

        if (dirty) {
            render_menu(games, sel, scroll, status, jit_ok, kJitSizeMb);
            dirty = false;
        }
        svcSleepThread(4000000ULL);  // 4 ms
    }

    ee_jit_shutdown();
    if (g_jit_ok) {
        jitClose(&g_jit);
        g_jit_ok = false;
    }
    framebufferClose(&g_fb);
    // Filesystem services and the sdmc mount are owned by libnx's startup/exit hooks.
    return 0;
}
