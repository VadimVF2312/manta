// Manta PC automated progress tester (headless).
//
// Runs a PS2 disc image (ISO, extracted directory or ELF) through the
// interpreter-only PC runtime without a window, feeds scripted controller
// input, captures screenshots as PNG, records a frame-tagged progress report
// and stops early on crashes (e.g. the EE jumping to a bogus PC).
//
// Build: pc\build.bat (produces build_pc\manta_autotest.exe).
#include "../src/system.h"
#include "../src/audio.h"
#include "../src/loader/elf.h"
#include "../src/loader/iso.h"
#include "../src/loader/dir_disc.h"
#include "../src/ee/cpu.h"
#include "../src/version.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#if defined(_WIN32) && (defined(_M_X64) || defined(__x86_64__))
// Windows x86-64: give the headless tester a real executable JIT buffer so the native
// recompiler path can be exercised.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
static u8* g_autotest_jit = nullptr;
extern "C" bool manta_jit_alloc(u32 size, u8** rw, u8** rx) {
    if (g_autotest_jit) return false;
    void* p = VirtualAlloc(nullptr, size, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE);
    if (!p) return false;
    g_autotest_jit = (u8*)p;
    *rw = g_autotest_jit;
    *rx = g_autotest_jit;
    return true;
}
extern "C" void manta_jit_publish(u32, u32) {}
extern "C" void manta_jit_writable(bool) {}
#elif (defined(__aarch64__) || defined(__x86_64__)) && !defined(_WIN32)
// AArch64 Linux host: give the headless tester a real executable JIT buffer so the
// static recompiler path (the one the Switch uses) can be exercised natively/under QEMU.
#include <sys/mman.h>
static u8* g_autotest_jit = nullptr;
extern "C" bool manta_jit_alloc(u32 size, u8** rw, u8** rx) {
    if (g_autotest_jit) return false;
    void* p = mmap(nullptr, size, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (p == MAP_FAILED) return false;
    g_autotest_jit = (u8*)p;
    *rw = g_autotest_jit;
    *rx = g_autotest_jit;
    return true;
}
extern "C" void manta_jit_publish(u32, u32) {}
extern "C" void manta_jit_writable(bool) {}
#else
extern "C" bool manta_jit_alloc(u32, u8**, u8**) { return false; }
extern "C" void manta_jit_publish(u32, u32) {}
extern "C" void manta_jit_writable(bool) {}
#endif

namespace {

struct PadEvent {
    u64 from = 0, to = 0;
    u16 mask = 0;
    int lx = -1, ly = -1, rx = -1, ry = -1;  // -1 = unchanged (0x80 neutral)
};

struct ShotInfo {
    u64 frame = 0;
    int w = 0, h = 0;
    size_t nonzero = 0, colored = 0, colors = 0;
    double diff_pct = -1.0;
    std::string png_path, ppm_path;
};

struct WatchStat {
    std::string label;
    std::string pattern;
    u64 count = 0;
    u64 first_frame = 0;
    std::string first_line;
    bool seen = false;
};

struct ErrStat {
    u64 count = 0;
    u64 first_frame = 0;
    std::string line;
};

struct ExpectStat {
    std::string pattern;
    bool found = false;
    u64 first_frame = 0;
};

struct Options {
    std::string iso, dir, elf;
    std::vector<std::string> guest_args;
    u64 frames = 6000;
    double timeout_sec = 0.0;
    u32 slice_budget = 0;
    std::string out_dir = "autotest_out";
    std::string save_dir;   // empty -> in-memory memory card only
    std::string log_path;   // empty -> <out_dir>/run.log; "-" -> no log file
    std::string audio_dump; // optional 48 kHz 16-bit stereo WAV output path
    std::string pads_spec;
    std::vector<std::string> pads_files;
    std::string profile;
    bool autoplay = false;
    bool skip_movies = false;
    u64 auto_start = 1200;
    u64 auto_every = 300;
    u64 auto_until = ~0ull;
    std::vector<u64> shot_frames;
    u64 shot_every = 0;
    bool save_vram = false;
    bool save_ppm = false;
    u64 heartbeat = 0;
    std::vector<std::string> stop_on;
    std::vector<std::string> expect;
    std::vector<std::string> forbid;
    std::vector<std::string> extra_watch;
    std::vector<std::string> dump_mem;    // "ADDR:LEN" hex dumps appended to the state report
    std::string dump_ram;                  // write the 32 MB EE RAM image here at stop
    std::string watch_write;               // "LO:HI" guest writes in range are logged to stderr
    int unknown_limit = 20;
    bool stop_on_error = true;
    bool quiet = false;
};

void usage() {
    std::printf(
        "Manta %s - PC automated progress tester (headless)\n"
        "\n"
        "Usage: manta_autotest --iso <disc.iso> [options]\n"
        "       manta_autotest --dir <extracted disc dir> [options]\n"
        "       manta_autotest --elf <file> [options]\n"
        "\n"
        "Input/run:\n"
        "  --iso PATH            disc image (or extracted directory)\n"
        "  --dir/--extracted/--unpacked DIR\n"
        "  --elf FILE            load an ELF directly\n"
        "  --frames N            stop after N vblanks (default 6000)\n"
        "  --timeout SEC         wall-clock limit in seconds (0 = none)\n"
        "  --slice-budget N      scheduler slice budget in cycles\n"
        "\n"
        "Automation:\n"
        "  --pads \"a-b:MASK;...\" controller script (frame range:hex button mask)\n"
        "  --pads-file FILE      read controller script from file (# comments allowed)\n"
        "  --autoplay            built-in attract/advance taps: Cross at frame 250,\n"
        "                        then Start+Cross every --auto-every frames\n"
        "  --skip-movies         press Start automatically while the IPU is decoding\n"
        "                        video (skips intro movies in test runs)\n"
        "  --auto-start N        first periodic tap frame (default 1200)\n"
        "  --auto-every N        period between periodic taps (default 300)\n"
        "  --auto-until N        stop periodic taps after this frame\n"
        "  --profile NAME        built-in script: splinter-cell\n"
        "  Button masks: SELECT=0001 START=0008 UP=0010 RIGHT=0020 DOWN=0040\n"
        "                LEFT=0080 TRIANGLE=1000 CIRCLE=2000 CROSS=4000 SQUARE=8000\n"
        "\n"
        "Output/report:\n"
        "  --out DIR             output directory (default autotest_out)\n"
        "  --save-dir DIR        keep memory-card saves in DIR/mc0.mcs (load + write back)\n"
        "  --log FILE            full emulator log (default <out>/run.log, '-' = off)\n"
        "  --shots F1,F2,...     capture PNG screenshots at these frames\n"
        "  --shot-every N        capture a PNG every N frames\n"
        "  --vram                also dump VRAM for each screenshot\n"
        "  --ppm                 also keep raw PPM next to PNG screenshots\n"
        "  --heartbeat N         print a status line every N frames\n"
        "  --watch SUBSTR        add a progress milestone pattern (repeatable)\n"
        "  --stop-on SUBSTR      stop when a log line contains SUBSTR (repeatable)\n"
        "  --stop-on-error       stop on unhandled EE opcodes / TRAP / halt (default on)\n"
        "  --no-stop-on-error    keep running after guest faults\n"
        "  --unknown-limit N     bogus-opcode lines tolerated before stopping (default 20)\n"
        "  --expect SUBSTR       require SUBSTR in the log (exit 4 if missing; repeatable)\n"
        "  --forbid SUBSTR       fail if SUBSTR appears in the log (repeatable)\n"
        "  --dump-mem ADDR:LEN   hex-dump guest memory at stop into the state report (repeatable)\n"
        "  --dump-ram FILE       write the full 32 MB EE RAM image to FILE at stop\n"
        "  --watch-write LO:HI   log guest writes in [LO,HI) to stderr (diagnostic, slow)\n"
        "  --quiet               only print the final summary\n"
        "  --version / --help\n",
        MANTA_VERSION);
}

bool parse_u64(const char* s, u64& out) {
    if (!s || !*s) return false;
    char* end = nullptr;
    unsigned long long v = std::strtoull(s, &end, 0);
    if (!end || *end) return false;
    out = (u64)v;
    return true;
}

bool parse_hex_pair(const std::string& s, u32& a, u32& b) {
    const size_t p = s.find(':');
    if (p == std::string::npos || p == 0 || p + 1 >= s.size()) return false;
    const std::string sa = s.substr(0, p), sb = s.substr(p + 1);
    char* e1 = nullptr;
    char* e2 = nullptr;
    const unsigned long long x = std::strtoull(sa.c_str(), &e1, 16);
    const unsigned long long y = std::strtoull(sb.c_str(), &e2, 16);
    if (!e1 || *e1 || !e2 || *e2) return false;
    a = (u32)x;
    b = (u32)y;
    return true;
}

bool parse_double(const char* s, double& out) {
    if (!s || !*s) return false;
    char* end = nullptr;
    double v = std::strtod(s, &end);
    if (!end || *end) return false;
    out = v;
    return true;
}

void parse_frames_list(const std::string& s, std::vector<u64>& out) {
    size_t pos = 0;
    while (pos < s.size()) {
        size_t comma = s.find(',', pos);
        std::string item = s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
        pos = (comma == std::string::npos) ? s.size() : comma + 1;
        while (!item.empty() && std::isspace((unsigned char)item.front())) item.erase(item.begin());
        while (!item.empty() && std::isspace((unsigned char)item.back())) item.pop_back();
        if (item.empty()) continue;
        char* end = nullptr;
        unsigned long long v = std::strtoull(item.c_str(), &end, 10);
        if (end && !*end) out.push_back((u64)v);
    }
}

bool parse_pad_line(const std::string& line, std::vector<PadEvent>& out) {
    size_t pos = 0;
    while (pos < line.size()) {
        size_t semi = line.find_first_of(";\n", pos);
        std::string item = line.substr(pos, semi == std::string::npos ? std::string::npos : semi - pos);
        pos = (semi == std::string::npos) ? line.size() : semi + 1;
        size_t hash = item.find('#');
        if (hash != std::string::npos) item.resize(hash);
        while (!item.empty() && std::isspace((unsigned char)item.front())) item.erase(item.begin());
        while (!item.empty() && std::isspace((unsigned char)item.back())) item.pop_back();
        if (item.empty()) continue;
        size_t colon = item.find(':');
        if (colon == std::string::npos) continue;
        std::string range = item.substr(0, colon), mask = item.substr(colon + 1);
        PadEvent ev;
        size_t dash = range.find('-');
        char* end = nullptr;
        ev.from = (u64)std::strtoull(range.substr(0, dash).c_str(), &end, 10);
        if (end && *end) continue;
        ev.to = (dash == std::string::npos)
                    ? ev.from
                    : (u64)std::strtoull(range.substr(dash + 1).c_str(), nullptr, 10);
        // Right side of ':' accepts comma-separated hex button mask and/or stick assignments (lx=XX,ly=XX,rx=XX,ry=XX).
        size_t tp = 0;
        while (tp < mask.size()) {
            size_t cm = mask.find(',', tp);
            std::string tok = mask.substr(tp, cm == std::string::npos ? std::string::npos : cm - tp);
            tp = (cm == std::string::npos) ? mask.size() : cm + 1;
            while (!tok.empty() && std::isspace((unsigned char)tok.front())) tok.erase(tok.begin());
            while (!tok.empty() && std::isspace((unsigned char)tok.back())) tok.pop_back();
            if (tok.empty()) continue;
            size_t eq = tok.find('=');
            if (eq != std::string::npos) {
                std::string k = tok.substr(0, eq);
                int v = (int)(std::strtoul(tok.substr(eq + 1).c_str(), nullptr, 16) & 0xFFu);
                if (k == "lx") ev.lx = v;
                else if (k == "ly") ev.ly = v;
                else if (k == "rx") ev.rx = v;
                else if (k == "ry") ev.ry = v;
            } else {
                ev.mask |= (u16)std::strtoul(tok.c_str(), nullptr, 16);
            }
        }
        if (ev.to < ev.from) std::swap(ev.from, ev.to);
        out.push_back(ev);
    }
    return true;
}

std::string trim_line(const char* s) {
    std::string out = s ? s : "";
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r')) out.pop_back();
    return out;
}

bool contains_ci(const std::string& hay, const char* needle) {
    if (!needle || !*needle) return false;
    const size_t n = std::strlen(needle);
    if (hay.size() < n) return false;
    auto lower = [](char c) { return (char)std::tolower((unsigned char)c); };
    for (size_t i = 0; i + n <= hay.size(); i++) {
        bool ok = true;
        for (size_t k = 0; k < n; k++) {
            if (lower(hay[i + k]) != lower(needle[k])) { ok = false; break; }
        }
        if (ok) return true;
    }
    return false;
}

// --- Minimal PNG writer (stored zlib blocks; no external dependencies) ---
u32 crc32_update(u32 crc, const u8* data, size_t n) {
    static u32 table[256];
    static bool init = false;
    if (!init) {
        for (u32 i = 0; i < 256; i++) {
            u32 c = i;
            for (int k = 0; k < 8; k++) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            table[i] = c;
        }
        init = true;
    }
    crc = ~crc;
    for (size_t i = 0; i < n; i++) crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
    return ~crc;
}

u32 adler32_calc(const u8* data, size_t n) {
    u32 a = 1, b = 0;
    for (size_t i = 0; i < n; i++) {
        a = (a + data[i]) % 65521u;
        b = (b + a) % 65521u;
    }
    return (b << 16) | a;
}

void put_be32(std::vector<u8>& out, u32 v) {
    out.push_back((u8)(v >> 24));
    out.push_back((u8)(v >> 16));
    out.push_back((u8)(v >> 8));
    out.push_back((u8)v);
}

void png_chunk(std::vector<u8>& out, const char tag[4], const u8* data, size_t n) {
    put_be32(out, (u32)n);
    size_t tag_start = out.size();
    out.insert(out.end(), tag, tag + 4);
    if (n) out.insert(out.end(), data, data + n);
    u32 crc = crc32_update(0, out.data() + tag_start, 4 + n);
    put_be32(out, crc);
}

bool write_png(const std::string& path, const u32* px, int w, int h) {
    if (!px || w <= 0 || h <= 0) return false;
    std::vector<u8> raw;
    raw.reserve((size_t)h * (1 + (size_t)w * 3));
    for (int y = 0; y < h; y++) {
        raw.push_back(0);  // filter: none
        for (int x = 0; x < w; x++) {
            u32 c = px[(size_t)y * w + x];
            raw.push_back((u8)((c >> 16) & 0xFF));
            raw.push_back((u8)((c >> 8) & 0xFF));
            raw.push_back((u8)(c & 0xFF));
        }
    }
    std::vector<u8> z;
    z.reserve(raw.size() + raw.size() / 65535 * 5 + 16);
    z.push_back(0x78);
    z.push_back(0x01);
    size_t off = 0;
    do {
        size_t chunk = std::min<size_t>(65535u, raw.size() - off);
        bool last = (off + chunk >= raw.size());
        z.push_back(last ? 1 : 0);
        u16 len = (u16)chunk;
        u16 nlen = (u16)~len;
        z.push_back((u8)(len & 0xFF));
        z.push_back((u8)(len >> 8));
        z.push_back((u8)(nlen & 0xFF));
        z.push_back((u8)(nlen >> 8));
        z.insert(z.end(), raw.begin() + (long)off, raw.begin() + (long)(off + chunk));
        off += chunk;
    } while (off < raw.size());
    put_be32(z, adler32_calc(raw.data(), raw.size()));

    std::vector<u8> png;
    static const u8 sig[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    png.insert(png.end(), sig, sig + 8);
    u8 ihdr[13] = {};
    ihdr[0] = (u8)(w >> 24); ihdr[1] = (u8)(w >> 16); ihdr[2] = (u8)(w >> 8); ihdr[3] = (u8)w;
    ihdr[4] = (u8)(h >> 24); ihdr[5] = (u8)(h >> 16); ihdr[6] = (u8)(h >> 8); ihdr[7] = (u8)h;
    ihdr[8] = 8; ihdr[9] = 2; ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;
    png_chunk(png, "IHDR", ihdr, sizeof(ihdr));
    png_chunk(png, "IDAT", z.data(), z.size());
    png_chunk(png, "IEND", nullptr, 0);
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    f.write((const char*)png.data(), (std::streamsize)png.size());
    return (bool)f;
}

bool write_ppm(const std::string& path, const u32* px, int w, int h) {
    if (!px || w <= 0 || h <= 0) return false;
    FILE* pf = std::fopen(path.c_str(), "wb");
    if (!pf) return false;
    std::fprintf(pf, "P6\n%d %d\n255\n", w, h);
    for (size_t i = 0; i < (size_t)w * h; i++) {
        u32 c = px[i];
        u8 rgb[3] = {(u8)(c >> 16), (u8)(c >> 8), (u8)c};
        std::fwrite(rgb, 1, 3, pf);
    }
    std::fclose(pf);
    return true;
}

void write_guest_argv(System& sys, const std::vector<std::string>& args, u32 ptr_table, u32 str_area) {
    u32 sp = str_area;
    for (size_t i = 0; i < args.size() && i < 16; i++) {
        sys.bus.write32(ptr_table + (u32)i * 4, sp);
        for (size_t k = 0; k <= args[i].size(); k++)
            sys.bus.write8(sp + (u32)k, k < args[i].size() ? (u8)args[i][k] : 0);
        sp += (u32)args[i].size() + 1;
        sp = (sp + 3) & ~3u;
    }
}

std::string fmt(const char* f, ...) {
    char buf[2048];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}

struct Runner {
    System& sys;
    Options& opt;
    std::vector<PadEvent> pads;
    std::vector<WatchStat> watches;
    std::vector<ErrStat> errs;
    std::map<std::string, size_t> err_index;
    std::vector<ExpectStat> expects;
    std::vector<ExpectStat> forbids;
    std::vector<ShotInfo> shots;
    std::vector<u32> prev_shot;
    int prev_w = 0, prev_h = 0;
    FILE* log_file = nullptr;
    u64 log_lines = 0, non_noise_lines = 0;
    u64 unknown_hits = 0;
    u64 fatal_count = 0;
    std::string stop_reason;
    bool stop_requested = false;
    bool forbidden_hit = false;
    std::string last_event;
    u64 last_event_frame = 0;
    std::string crash_line;
    u64 crash_frame = 0;
    u64 last_ipu_cmds = 0;

    Runner(System& s, Options& o) : sys(s), opt(o) {}

    void add_watch(const std::string& label, const std::string& pat) {
        WatchStat w;
        w.label = label;
        w.pattern = pat;
        watches.push_back(w);
    }

    void setup_watches() {
        add_watch("RPC bind", "[sif] RPC bind sid=");
        add_watch("DARE load image", "[dare] diLoadImage");
        add_watch("DARE unload image", "[dare] diUnloadImage");
        add_watch("DARE search info", "[dare] diSearchInfo");
        add_watch("DARE search file", "[dare] diSearchFile");
        add_watch("DARE read", "[dare] read \"");
        add_watch("FILEIO open ok", "-> fd=");
        add_watch("FILEIO open failed", "[fileio] open \"");
        add_watch("FILEIO read", "[fileio] read");
        add_watch("DARE prefetch", "prefetch start");
        add_watch("not found", "NOT FOUND");
        add_watch("invalid handle", "invalid handle");
        add_watch("EE BREAK", "[ee] BREAK");
        add_watch("unhandled", "unhandled");
        add_watch("EE unknown opcode", "[ee] unknown");
        add_watch("EE TRAP/halt", "[ee] TRAP");
        for (const auto& p : opt.extra_watch) add_watch(p, p);
        for (const auto& p : opt.expect) {
            ExpectStat e;
            e.pattern = p;
            expects.push_back(e);
        }
        for (const auto& p : opt.forbid) {
            ExpectStat e;
            e.pattern = p;
            forbids.push_back(e);
        }
    }

    void on_log(const char* text) {
        std::string line = trim_line(text);
        if (log_file) {
            std::fwrite(text, 1, std::strlen(text), log_file);
        }
        log_lines++;
        const bool noise = line.rfind("[irq", 0) == 0 || line.rfind("[sch]", 0) == 0 ||
                           line.rfind("[kernel]", 0) == 0 || line.rfind("[irq-sys]", 0) == 0;
        if (!noise) {
            non_noise_lines++;
            last_event = line;
            last_event_frame = sys.gs.frame_count;
        }
        const u64 frame = sys.gs.frame_count;
        for (auto& w : watches) {
            if (line.find(w.pattern) != std::string::npos) {
                if (!w.seen) {
                    w.seen = true;
                    w.first_frame = frame;
                    w.first_line = line;
                }
                w.count++;
            }
        }
        for (auto& e : expects) {
            if (!e.found && line.find(e.pattern) != std::string::npos) {
                e.found = true;
                e.first_frame = frame;
            }
        }
        for (auto& e : forbids) {
            if (!e.found && line.find(e.pattern) != std::string::npos) {
                e.found = true;
                e.first_frame = frame;
                forbidden_hit = true;
                if (stop_reason.empty()) {
                    stop_reason = "forbidden pattern \"" + e.pattern + "\" at frame " + std::to_string(frame);
                }
                stop_requested = true;
            }
        }
        for (const auto& p : opt.stop_on) {
            if (!p.empty() && line.find(p) != std::string::npos) {
                if (stop_reason.empty()) {
                    stop_reason = "stop pattern \"" + p + "\" at frame " + std::to_string(frame) + ": " + line;
                }
                stop_requested = true;
            }
        }
        // Error / warning aggregation.
        static const char* kErrKeys[] = {"FAILED", "NOT FOUND", "invalid", "unhandled", "unknown",
                                         "error", "TRAP", "CPU halted", "assert", "bad ", "denied"};
        bool is_err = false;
        for (const char* k : kErrKeys) {
            if (contains_ci(line, k)) { is_err = true; break; }
        }
        if (is_err) {
            auto it = err_index.find(line);
            if (it == err_index.end()) {
                ErrStat es;
                es.count = 1;
                es.first_frame = frame;
                es.line = line;
                err_index[line] = errs.size();
                errs.push_back(es);
            } else {
                errs[it->second].count++;
            }
        }
        // Guest fault detection.
        if (opt.stop_on_error) {
            bool bogus = line.find("[ee] unknown ") != std::string::npos;
            bool hard = line.find("[ee] TRAP") != std::string::npos ||
                        line.find("[ee] CPU halted") != std::string::npos ||
                        line.find("[ee] CPU error") != std::string::npos;
            if (bogus) {
                if (unknown_hits == 0) {
                    crash_line = line;
                    crash_frame = frame;
                }
                unknown_hits++;
                if ((int)unknown_hits >= opt.unknown_limit) {
                    fatal_count++;
                    if (stop_reason.empty()) {
                        stop_reason = "bogus EE execution (" + std::to_string(unknown_hits) + " unknown opcodes, first: " +
                                      crash_line + " at frame " + std::to_string(crash_frame) + ")";
                    }
                    stop_requested = true;
                }
            } else if (hard) {
                fatal_count++;
                crash_line = line;
                crash_frame = frame;
                if (stop_reason.empty()) {
                    stop_reason = "guest fault at frame " + std::to_string(frame) + ": " + line;
                }
                stop_requested = true;
            }
        }
    }

    u64 audio_nonzero_samples = 0;
    int audio_peak_sample = 0;

    void apply_pads() {
        u16 btns = 0;
        u8 lx = 0x80, ly = 0x80, rx = 0x80, ry = 0x80;
        const u64 f = sys.gs.frame_count;
        for (const auto& ev : pads) {
            if (f >= ev.from && f <= ev.to) {
                btns |= ev.mask;
                if (ev.lx >= 0) lx = (u8)ev.lx;
                if (ev.ly >= 0) ly = (u8)ev.ly;
                if (ev.rx >= 0) rx = (u8)ev.rx;
                if (ev.ry >= 0) ry = (u8)ev.ry;
            }
        }
        sys.pad.buttons = btns;
        sys.pad.lx = lx;
        sys.pad.ly = ly;
        sys.pad.rx = rx;
        sys.pad.ry = ry;
    }

    void capture_shot(u64 frame) {
        sys.gs_present();
        ShotInfo info;
        info.frame = frame;
        info.w = sys.gs.out_w;
        info.h = sys.gs.out_h;
        const size_t npix = sys.gs.out.size();
        std::unordered_set<u32> colors;
        colors.reserve(4096);
        size_t diff = 0;
        const bool can_diff = !prev_shot.empty() && prev_w == info.w && prev_h == info.h &&
                              prev_shot.size() == npix;
        for (size_t i = 0; i < npix; i++) {
            u32 c = sys.gs.out[i];
            if (c) info.nonzero++;
            if ((c & 0xFF) || ((c >> 8) & 0xFF)) info.colored++;
            colors.insert(c);
            if (can_diff && prev_shot[i] != c) diff++;
        }
        info.colors = colors.size();
        if (can_diff && npix) info.diff_pct = 100.0 * (double)diff / (double)npix;

        std::filesystem::create_directories(opt.out_dir);
        std::string base = opt.out_dir + "/shot_" + std::to_string(frame);
        if (write_png(base + ".png", sys.gs.out.data(), info.w, info.h)) info.png_path = base + ".png";
        if (opt.save_ppm && write_ppm(base + ".ppm", sys.gs.out.data(), info.w, info.h))
            info.ppm_path = base + ".ppm";
        if (opt.save_vram && sys.gs.vram) {
            std::string vp = opt.out_dir + "/vram_" + std::to_string(frame) + ".bin";
            if (FILE* vf = std::fopen(vp.c_str(), "wb")) {
                std::fwrite(sys.gs.vram, 1, kGsVramSize, vf);
                std::fclose(vf);
            }
        }
        prev_shot = sys.gs.out;
        prev_w = info.w;
        prev_h = info.h;
        shots.push_back(info);
        if (!opt.quiet) {
            if (info.diff_pct >= 0.0)
                std::printf("shot frame=%llu %dx%d nonzero=%zu colored=%zu colors=%zu diff=%.2f%% %s\n",
                            (unsigned long long)frame, info.w, info.h, info.nonzero, info.colored,
                            info.colors, info.diff_pct, info.png_path.c_str());
            else
                std::printf("shot frame=%llu %dx%d nonzero=%zu colored=%zu colors=%zu %s\n",
                            (unsigned long long)frame, info.w, info.h, info.nonzero, info.colored,
                            info.colors, info.png_path.c_str());
            std::fflush(stdout);
        }
    }

    void dump_state(std::vector<std::string>& lines) {
        auto add = [&](const std::string& s) { lines.push_back(s); };
        add(fmt("cpu: pc=%08x thread=%u in_irq=%d idle=%d halt=%d exit=%d code=%d stop=%x",
                sys.cpu.pc, sys.current_thread, sys.in_irq ? 1 : 0, sys.idle ? 1 : 0,
                sys.halt_cpu ? 1 : 0, sys.exit_requested ? 1 : 0, sys.exit_code, sys.cpu.stop));
        add(fmt("time: frames=%llu prims=%llu insns=%llu blocks=%llu dma=%llu",
                (unsigned long long)sys.gs.frame_count, (unsigned long long)sys.gs_prims,
                (unsigned long long)sys.insns_run, (unsigned long long)sys.blocks_run,
                (unsigned long long)sys.dma_transfers));
        add(fmt("intc: stat=%08x mask=%08x delay=%u cop0_status=%08x next_vblank=%llu counter=%llu",
                sys.i_stat, sys.i_mask, sys.intc_delay, sys.cpu.cop0[12],
                (unsigned long long)sys.next_vblank, (unsigned long long)sys.counter));
        add(fmt("jit: ready=%d issued=%u used=%u reclaims=%u", ee_jit_ready() ? 1 : 0,
                ee_jit_issued_count(), ee_jit_used(), ee_jit_cache_reclaims()));
        add(fmt("ipu: commands=%llu busy=%d ctrl=%08x cmd=%08x",
                (unsigned long long)sys.ipu.commands, sys.ipu.busy ? 1 : 0,
                sys.ipu.ctrl, sys.ipu.cmd));
        add(fmt("gs: out=%dx%d disp1=%016llx fb1=%016llx disp2=%016llx fb2=%016llx draw_fb=%08x",
                sys.gs.out_w, sys.gs.out_h, (unsigned long long)sys.gs.display1,
                (unsigned long long)sys.gs.dispfb1, (unsigned long long)sys.gs.display2,
                (unsigned long long)sys.gs.dispfb2, sys.gs.draw_fb));
        add("regs:");
        std::string r1 = "  ";
        for (int r = 0; r < 32; r++) {
            r1 += fmt(" r%d=%08x", r, gpr32(sys.cpu, r));
            if ((r % 8) == 7) {
                add(r1);
                r1 = "  ";
            }
        }
        add("threads:");
        for (const auto& t : sys.threads) {
            add(fmt("  thr=%u status=%u wait=%u/%u prio=%u pc=%08x ra=%08x sp=%08x",
                    t.id, (u32)t.status, (u32)t.wait_type, t.wait_id, (u32)t.priority,
                    t.ctx.pc, gpr32(t.ctx, 31), gpr32(t.ctx, 29)));
        }
        add("dmac:");
        for (int ch = 0; ch < 10; ch++) {
            const auto& c = sys.dmac[ch];
            if (c.chcr || c.madr || c.qwc || c.tadr)
                add(fmt("  dmac%d chcr=%08x madr=%08x qwc=%08x tadr=%08x", ch, c.chcr, c.madr, c.qwc, c.tadr));
        }
        {
            u32 pcs[96], meta[96];
            const int n = ee_pc_hist_get(pcs, meta, 96);
            if (n > 0) {
                add(fmt("pc history (last %d interpreter instructions, oldest first):", n));
                std::string l;
                for (int i = 0; i < n; i++) {
                    l += fmt("%s%08x", (i % 8) ? " " : (i ? "\n  " : "  "), pcs[i]);
                    if (i == 0) l = "  " + fmt("%08x", pcs[i]);
                }
                if (!l.empty()) add(l);
                std::string m;
                for (int i = 0; i < n; i++) {
                    if ((i % 16) == 0) m += (i ? "\n  " : "  ");
                    m += fmt("%u%s ", meta[i] >> 8, (meta[i] & 1) ? "i" : "");
                }
                add("pc history thread/irq (i = in_irq):");
                add(m);
            }
        }
        for (const auto& spec : opt.dump_mem) {
            u32 a = 0, len = 0;
            if (!parse_hex_pair(spec, a, len)) continue;
            if (len > 0x2000) len = 0x2000;
            add(fmt("memory %08x..%08x:", a, a + len));
            for (u32 off = 0; off < len; off += 16) {
                std::string l = fmt("  %08x:", a + off);
                std::string asc = " ";
                for (u32 k = 0; k < 16 && off + k < len; k++) {
                    const u8 v = sys.bus.read8(a + off + k);
                    l += fmt(" %02x", v);
                    asc.push_back((v >= 0x20 && v < 0x7f) ? (char)v : '.');
                }
                add(l + " " + asc);
            }
        }
        add("recent non-noise log:");
        // sys.log keeps the last ~512KB; show the tail that is not scheduler noise.
        std::vector<std::string> tail;
        const std::string& lg = sys.log;
        size_t start = 0;
        for (size_t i = 0; i <= lg.size(); i++) {
            if (i == lg.size() || lg[i] == '\n') {
                std::string l = lg.substr(start, i - start);
                start = i + 1;
                if (l.rfind("[irq", 0) == 0 || l.rfind("[sch]", 0) == 0 || l.rfind("[kernel]", 0) == 0) continue;
                tail.push_back(l);
                if (tail.size() > 24) tail.erase(tail.begin());
            }
        }
        for (const auto& l : tail) add("  " + l);
    }

    std::string build_report(const std::string& input_desc, const std::string& mode,
                             double elapsed_sec, const std::string& exit_reason,
                             std::vector<std::string>& state_lines) {
        std::string r;
        auto line = [&](const std::string& s) { r += s; r += "\n"; };
        line("Manta autotest report");
        line("input: " + input_desc + " (" + mode + ")");
        line("result: " + exit_reason);
        const double fps = elapsed_sec > 0.0 ? (double)sys.gs.frame_count / elapsed_sec : 0.0;
        line(fmt("frames: %llu  time: %.2fs  speed: %.1f fps", (unsigned long long)sys.gs.frame_count,
                 elapsed_sec, fps));
        {
            const audio::Stats ast = audio::stats();
            line(fmt("audio: frames=%llu voice_batches=%llu irqs=%llu nonzero=%llu peak=%d",
                     (unsigned long long)ast.frames, (unsigned long long)ast.voice_batches,
                     (unsigned long long)ast.irqs, (unsigned long long)audio_nonzero_samples,
                     audio_peak_sample));
        }
        line(fmt("log: %llu lines (%llu non-noise)  stop_reason: %s", (unsigned long long)log_lines,
                 (unsigned long long)non_noise_lines, stop_reason.empty() ? "-" : stop_reason.c_str()));
        std::vector<const WatchStat*> wseen;
        for (const auto& w : watches) if (w.seen) wseen.push_back(&w);
        std::sort(wseen.begin(), wseen.end(), [](const WatchStat* a, const WatchStat* b) {
            return a->first_frame < b->first_frame;
        });
        line("");
        line("progress milestones (first occurrence):");
        for (const auto* w : wseen) {
            std::string ex = w->first_line;
            if (ex.size() > 110) ex = ex.substr(0, 110) + "...";
            line(fmt("  frame %-7llu count %-7llu %-18s %s", (unsigned long long)w->first_frame,
                     (unsigned long long)w->count, w->label.c_str(), ex.c_str()));
        }
        if (wseen.empty()) line("  (none)");
        if (!errs.empty()) {
            std::vector<const ErrStat*> es;
            for (const auto& e : errs) es.push_back(&e);
            std::sort(es.begin(), es.end(), [](const ErrStat* a, const ErrStat* b) { return a->count > b->count; });
            line("");
            line("errors / warnings (aggregated, top 30):");
            for (size_t i = 0; i < es.size() && i < 30; i++) {
                std::string ex = es[i]->line;
                if (ex.size() > 120) ex = ex.substr(0, 120) + "...";
                line(fmt("  count %-8llu first frame %-7llu %s", (unsigned long long)es[i]->count,
                         (unsigned long long)es[i]->first_frame, ex.c_str()));
            }
            if (es.size() > 30)
                line(fmt("  ... and %zu more distinct error lines", es.size() - 30));
        }
        if (!shots.empty()) {
            line("");
            line("screenshots:");
            for (const auto& s : shots) {
                std::string d = s.diff_pct >= 0.0 ? fmt(" diff=%.2f%%", s.diff_pct) : std::string();
                line(fmt("  frame %-7llu %dx%d nonzero=%zu colored=%zu colors=%zu%s -> %s",
                         (unsigned long long)s.frame, s.w, s.h, s.nonzero, s.colored, s.colors,
                         d.c_str(), s.png_path.c_str()));
            }
        }
        if (!expects.empty() || !forbids.empty()) {
            line("");
            line("checks:");
            for (const auto& e : expects) {
                line(fmt("  expect %-40s %s", e.pattern.c_str(),
                         e.found ? fmt("OK (frame %llu)", (unsigned long long)e.first_frame).c_str() : "MISSING"));
            }
            for (const auto& e : forbids) {
                line(fmt("  forbid %-40s %s", e.pattern.c_str(),
                         e.found ? fmt("HIT (frame %llu)", (unsigned long long)e.first_frame).c_str() : "OK"));
            }
        }
        if (!state_lines.empty()) {
            line("");
            line("state:");
            for (const auto& s : state_lines) line(s);
        }
        return r;
    }
};

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    bool profile_set = false;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto need = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "manta_autotest: %s needs a value\n", name);
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--") {
            for (int k = i + 1; k < argc; k++) opt.guest_args.push_back(argv[k]);
            break;
        }
        if (a == "--help" || a == "-h") { usage(); return 0; }
        if (a == "--version") { std::printf("manta_autotest %s\n", MANTA_VERSION); return 0; }
        if (a == "--iso") { opt.iso = need("--iso"); continue; }
        if (a == "--dir" || a == "--extracted" || a == "--unpacked") { opt.dir = need("--dir"); continue; }
        if (a == "--elf") { opt.elf = need("--elf"); continue; }
        if (a == "--frames") {
            u64 v = 0;
            if (!parse_u64(need("--frames"), v)) { std::fprintf(stderr, "bad --frames\n"); return 2; }
            opt.frames = v;
            continue;
        }
        if (a == "--timeout") {
            if (!parse_double(need("--timeout"), opt.timeout_sec)) { std::fprintf(stderr, "bad --timeout\n"); return 2; }
            continue;
        }
        if (a == "--slice-budget") {
            u64 v = 0;
            if (!parse_u64(need("--slice-budget"), v)) { std::fprintf(stderr, "bad --slice-budget\n"); return 2; }
            opt.slice_budget = (u32)v;
            continue;
        }
        if (a == "--out") { opt.out_dir = need("--out"); continue; }
        if (a == "--save-dir") { opt.save_dir = need("--save-dir"); continue; }
        if (a == "--log") { opt.log_path = need("--log"); continue; }
        if (a == "--audio-dump") { opt.audio_dump = need("--audio-dump"); continue; }
        if (a == "--pads") { opt.pads_spec = need("--pads"); continue; }
        if (a == "--pads-file") { opt.pads_files.push_back(need("--pads-file")); continue; }
        if (a == "--profile") { opt.profile = need("--profile"); profile_set = true; continue; }
        if (a == "--autoplay") { opt.autoplay = true; continue; }
        if (a == "--skip-movies") { opt.skip_movies = true; continue; }
        if (a == "--auto-start") {
            u64 v = 0;
            if (!parse_u64(need("--auto-start"), v)) return 2;
            opt.auto_start = v;
            continue;
        }
        if (a == "--auto-every") {
            u64 v = 0;
            if (!parse_u64(need("--auto-every"), v)) return 2;
            opt.auto_every = std::max<u64>(1, v);
            continue;
        }
        if (a == "--auto-until") {
            u64 v = 0;
            if (!parse_u64(need("--auto-until"), v)) return 2;
            opt.auto_until = v;
            continue;
        }
        if (a == "--shots") { parse_frames_list(need("--shots"), opt.shot_frames); continue; }
        if (a == "--shot-every") {
            u64 v = 0;
            if (!parse_u64(need("--shot-every"), v)) return 2;
            opt.shot_every = v;
            continue;
        }
        if (a == "--vram") { opt.save_vram = true; continue; }
        if (a == "--ppm") { opt.save_ppm = true; continue; }
        if (a == "--heartbeat") {
            u64 v = 0;
            if (!parse_u64(need("--heartbeat"), v)) return 2;
            opt.heartbeat = v;
            continue;
        }
        if (a == "--watch") { opt.extra_watch.push_back(need("--watch")); continue; }
        if (a == "--stop-on") { opt.stop_on.push_back(need("--stop-on")); continue; }
        if (a == "--expect") { opt.expect.push_back(need("--expect")); continue; }
        if (a == "--forbid") { opt.forbid.push_back(need("--forbid")); continue; }
        if (a == "--dump-mem") {
            const char* v = need("--dump-mem");
            u32 x = 0, y = 0;
            if (!parse_hex_pair(v, x, y)) { std::fprintf(stderr, "bad --dump-mem (want ADDR:LEN hex)\n"); return 2; }
            opt.dump_mem.push_back(v);
            continue;
        }
        if (a == "--dump-ram") { opt.dump_ram = need("--dump-ram"); continue; }
        if (a == "--watch-write") {
            const char* v = need("--watch-write");
            u32 x = 0, y = 0;
            if (!parse_hex_pair(v, x, y) || x >= y) { std::fprintf(stderr, "bad --watch-write (want LO:HI hex)\n"); return 2; }
            opt.watch_write = v;
            continue;
        }
        if (a == "--unknown-limit") {
            u64 v = 0;
            if (!parse_u64(need("--unknown-limit"), v)) return 2;
            opt.unknown_limit = (int)v;
            continue;
        }
        if (a == "--stop-on-error") { opt.stop_on_error = true; continue; }
        if (a == "--no-stop-on-error") { opt.stop_on_error = false; continue; }
        if (a == "--quiet") { opt.quiet = true; continue; }
        if (!a.empty() && a[0] == '-') {
            std::fprintf(stderr, "manta_autotest: unknown option: %s\n", a.c_str());
            usage();
            return 2;
        }
        opt.guest_args.push_back(a);
    }
    if (!opt.iso.empty() && opt.dir.empty() && opt.elf.empty() && DirDisc::is_directory(opt.iso)) {
        opt.dir = opt.iso;
        opt.iso.clear();
    }
    if (opt.iso.empty() && opt.dir.empty() && opt.elf.empty()) {
        usage();
        return 2;
    }
    std::filesystem::create_directories(opt.out_dir);
    if (opt.log_path.empty()) opt.log_path = opt.out_dir + "/run.log";

    auto sys_holder = std::make_unique<System>();
    System& sys = *sys_holder;
    if (!opt.save_dir.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(opt.save_dir, ec);
        const std::string save_file = (std::filesystem::path(opt.save_dir) / "mc0.mcs").string();
        sys.memcard.loader = [save_file](std::vector<u8>& out) {
            std::ifstream f(save_file, std::ios::binary);
            if (!f) return false;
            f.seekg(0, std::ios::end);
            const std::streamoff n = f.tellg();
            if (n < 0) return false;
            f.seekg(0, std::ios::beg);
            out.resize((size_t)n);
            if (n && !f.read((char*)out.data(), n)) return false;
            return true;
        };
        sys.memcard.saver = [save_file](const std::vector<u8>& bytes) {
            std::ofstream f(save_file, std::ios::binary | std::ios::trunc);
            if (!f) return;
            if (!bytes.empty()) f.write((const char*)bytes.data(), (std::streamsize)bytes.size());
            f.flush();
        };
    }
    if (opt.slice_budget) sys.slice_budget = opt.slice_budget;
    sys.pad.skip_movies = opt.skip_movies;
    if (!opt.watch_write.empty()) {
        u32 lo = 0, hi = 0;
        if (parse_hex_pair(opt.watch_write, lo, hi)) {
            g_watch_lo = lo;
            g_watch_hi = hi;
            g_watch_budget = 2000000;
        }
    }
    ee_pc_hist_enable(false);
    Runner run(sys, opt);
    run.setup_watches();

    // Resolve pad script.
    if (profile_set) {
        if (opt.profile == "splinter-cell") {
            parse_pad_line("250-260:4000;1500-1505:0008;1510-1515:4000;2100-2105:0008;"
                           "2110-2115:4000;2400-2405:0008;2410-2415:4000;"
                           "3420-3430:4000;3650-3660:4000;3800-3810:0040;3850-3860:4000;"
                           "4000-4010:0010;4050-4060:4000;5300-5310:4000",
                           run.pads);
        } else if (opt.profile != "none") {
            std::fprintf(stderr, "manta_autotest: unknown profile: %s\n", opt.profile.c_str());
            return 2;
        }
    }
    if (!opt.pads_spec.empty()) parse_pad_line(opt.pads_spec, run.pads);
    for (const auto& pf : opt.pads_files) {
        std::ifstream f(pf);
        if (!f) {
            std::fprintf(stderr, "manta_autotest: cannot read pads file %s\n", pf.c_str());
            return 2;
        }
        std::string line;
        while (std::getline(f, line)) parse_pad_line(line, run.pads);
    }
    if (opt.autoplay) {
        run.pads.push_back(PadEvent{250, 260, 0x4000});
        for (u64 f = opt.auto_start; f <= opt.auto_until && f < opt.frames; f += opt.auto_every) {
            run.pads.push_back(PadEvent{f, f + 5, 0x0008});       // Start
            run.pads.push_back(PadEvent{f + 10, f + 15, 0x4000}); // Cross
        }
    }

    // Open log file.
    if (opt.log_path != "-") {
        run.log_file = std::fopen(opt.log_path.c_str(), "wb");
        if (!run.log_file) std::fprintf(stderr, "manta_autotest: cannot write %s\n", opt.log_path.c_str());
    }
    sys.log_cb = [&run](const char* line) { run.on_log(line); };

    IsoImage iso;
    iso.set_log([&sys](const std::string& line) { sys.log += line; });
    DirDisc dir;
    std::vector<u8> elf_data;
    std::string guest_argv0;
    std::string input_desc, mode;

    auto finish_early = [&](const std::string& msg) -> int {
        sys.log_cb = nullptr;
        if (run.log_file) { std::fclose(run.log_file); run.log_file = nullptr; }
        std::printf("manta_autotest: %s\n", msg.c_str());
        return 1;
    };

    if (!opt.iso.empty()) {
        input_desc = opt.iso;
        mode = "iso";
        if (!iso.open(opt.iso)) return finish_early("ISO error: " + iso.error());
        std::string boot = iso.boot_elf_path();
        if (boot.empty()) return finish_early("cannot boot from ISO: no boot path in SYSTEM.CNF");
        if (!iso.load_file(boot, elf_data))
            return finish_early("cannot load " + boot + " from ISO: " + iso.error());
        guest_argv0 = boot;
        sys.file_loader = [&iso](const std::string& p, std::vector<u8>& out) { return iso.load_file(p, out); };
        sys.file_range_loader = [&iso](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
            return iso.load_file_range(p, off, size, out);
        };
        sys.file_size_loader = [&iso](const std::string& p, u64& out) { return iso.file_size(p, out); };
    } else if (!opt.dir.empty()) {
        input_desc = opt.dir;
        mode = "dir";
        dir.root = opt.dir;
        std::string boot = dir.boot_path();
        if (boot.empty()) return finish_early(opt.dir + "/SYSTEM.CNF has no BOOT2 entry");
        if (!dir.read(boot, elf_data))
            return finish_early("cannot load " + boot + " from " + opt.dir);
        guest_argv0 = boot;
        sys.file_loader = [&dir](const std::string& p, std::vector<u8>& out) { return dir.read(p, out); };
        sys.file_range_loader = [&dir](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
            return dir.read_range(p, off, size, out);
        };
        sys.file_size_loader = [&dir](const std::string& p, u64& out) { return dir.file_size(p, out); };
    } else {
        input_desc = opt.elf;
        mode = "elf";
        std::ifstream f(opt.elf, std::ios::binary);
        if (!f) return finish_early("cannot read " + opt.elf);
        f.seekg(0, std::ios::end);
        std::streamoff n = f.tellg();
        f.seekg(0, std::ios::beg);
        if (n > 0) {
            elf_data.resize((size_t)n);
            f.read((char*)elf_data.data(), n);
        }
        size_t slash = opt.elf.find_last_of("/\\");
        guest_argv0 = (slash == std::string::npos) ? opt.elf : opt.elf.substr(slash + 1);
    }

    u32 entry = 0, gp = 0;
    if (!elf_load_image(sys, elf_data.data(), elf_data.size(), entry, gp)) {
        return finish_early("failed to load ELF");
    }
    std::vector<std::string> args;
    args.push_back(guest_argv0);
    for (auto& g : opt.guest_args) args.push_back(g);
    write_guest_argv(sys, args, 0x00018000u, 0x00019000u);
    sys.exec_ps2(entry, gp, (int)args.size(), 0x00018000u);
    u32 jit_mb = 16;
    if (const char* e = std::getenv("MANTA_JIT_MB")) {
        const int v = std::atoi(e);
        if (v >= 1 && v <= 256) jit_mb = (u32)v;
    }
    const bool jit_ready = ee_jit_init(jit_mb << 20);
    ee_pc_hist_enable(!jit_ready);
    if (!opt.quiet) {
        std::printf("manta_autotest: jit=%s (%u MB)\n", jit_ready ? "on" : "off", jit_mb);
        std::fflush(stdout);
    }

    std::vector<u64> shot_targets = opt.shot_frames;
    if (opt.shot_every) {
        for (u64 f = opt.shot_every; f <= opt.frames; f += opt.shot_every) {
            if (opt.frames && f <= opt.frames) shot_targets.push_back(f);
        }
    }
    std::sort(shot_targets.begin(), shot_targets.end());
    shot_targets.erase(std::unique(shot_targets.begin(), shot_targets.end()), shot_targets.end());
    size_t next_shot = 0;

    if (!opt.quiet) {
        std::printf("manta_autotest: input=%s mode=%s entry=%08x max_frames=%llu pads=%zu shots=%zu out=%s\n",
                    input_desc.c_str(), mode.c_str(), entry, (unsigned long long)opt.frames,
                    run.pads.size(), shot_targets.size(), opt.out_dir.c_str());
        std::printf("manta_autotest: log=%s\n", opt.log_path.c_str());
        std::fflush(stdout);
    }

    std::ofstream wav_out;
    u64 wav_bytes = 0;
    if (!opt.audio_dump.empty()) {
        std::filesystem::create_directories(std::filesystem::path(opt.audio_dump).parent_path().empty()
            ? std::filesystem::path(".") : std::filesystem::path(opt.audio_dump).parent_path());
        wav_out.open(opt.audio_dump, std::ios::binary | std::ios::trunc);
        if (wav_out) {
            u8 hdr[44]{};
            wav_out.write((const char*)hdr, 44);
        }
    }
    audio::set_sink([&](const s16* pcm, size_t frames) {
        const size_t n = frames * 2u;
        for (size_t i = 0; i < n; ++i) {
            const int v = pcm[i] < 0 ? -(int)pcm[i] : (int)pcm[i];
            if (v) {
                run.audio_nonzero_samples++;
                if (v > run.audio_peak_sample) run.audio_peak_sample = v;
            }
        }
        if (wav_out) {
            const size_t nb = frames * 4u;
            wav_out.write((const char*)pcm, (std::streamsize)nb);
            wav_bytes += nb;
        }
    });

    const auto t0 = std::chrono::steady_clock::now();
    auto t_last_hb = t0;
    u64 hb_frames = 0;
    std::string exit_reason = "max frames reached";
    bool timed_out = false;
    while (!sys.exit_requested && !sys.halt_cpu) {
        const u64 frame = sys.gs.frame_count;
        if (opt.frames && frame >= opt.frames) { exit_reason = "max frames reached"; break; }
        run.apply_pads();
        sys.run_slice();
        const u64 frame_now = sys.gs.frame_count;
        while (next_shot < shot_targets.size() && frame_now >= shot_targets[next_shot]) {
            run.capture_shot(shot_targets[next_shot]);
            next_shot++;
        }
        if (run.stop_requested) {
            exit_reason = "stopped: " + run.stop_reason;
            break;
        }
        if (sys.exit_requested) {
            exit_reason = fmt("guest exit (code %d) at frame %llu", sys.exit_code,
                              (unsigned long long)sys.gs.frame_count);
            break;
        }
        if (sys.halt_cpu) {
            exit_reason = fmt("cpu halted at frame %llu pc=%08x", (unsigned long long)sys.gs.frame_count, sys.cpu.pc);
            break;
        }
        if (opt.heartbeat && frame_now >= hb_frames + opt.heartbeat) {
            hb_frames = (frame_now / opt.heartbeat) * opt.heartbeat;
            auto now = std::chrono::steady_clock::now();
            double el = std::chrono::duration<double>(now - t0).count();
            if (run.log_file) std::fflush(run.log_file);
            std::string ev = run.last_event;
            if (ev.size() > 72) ev = ev.substr(0, 72) + "...";
            std::printf("[hb] frame=%llu t=%.1fs fps=%.1f pc=%08x thr=%u prims=%llu ipu_cmd=%llu last(f%llu)=%s\n",
                        (unsigned long long)frame_now, el, el > 0.0 ? (double)frame_now / el : 0.0,
                        sys.cpu.pc, sys.current_thread, (unsigned long long)sys.gs_prims,
                        (unsigned long long)sys.ipu.commands, (unsigned long long)run.last_event_frame,
                        ev.c_str());
            std::fflush(stdout);
            t_last_hb = now;
            (void)t_last_hb;
        }
        if (opt.timeout_sec > 0.0) {
            auto now = std::chrono::steady_clock::now();
            double el = std::chrono::duration<double>(now - t0).count();
            if (el >= opt.timeout_sec) { timed_out = true; exit_reason = fmt("timeout at %.1fs", el); break; }
        }
    }
    if (exit_reason == "max frames reached" && sys.gs.frame_count < opt.frames && !sys.exit_requested && !sys.halt_cpu) {
        // loop exited naturally via stop_requested already handled; keep reason
    }
    if (run.forbidden_hit && exit_reason.rfind("stopped:", 0) != 0) {
        exit_reason += " (forbidden pattern hit)";
    }
    auto t1 = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(t1 - t0).count();

    // Capture a final screenshot at the stopping frame if it was not requested yet.
    // (Only when stopped early by a fault/stop pattern; max-frames callers ask for shots explicitly.)
    const bool abnormal = run.stop_requested || timed_out || sys.halt_cpu;
    if (abnormal && sys.gs.frame_count > 0) {
        u64 f = sys.gs.frame_count;
        bool already = false;
        for (const auto& s : run.shots) if (s.frame == f) already = true;
        if (!already) run.capture_shot(f);
    }

    std::vector<std::string> state_lines;
    run.dump_state(state_lines);
    const std::string report = run.build_report(input_desc, mode, elapsed, exit_reason, state_lines);
    {
        std::ofstream rf(opt.out_dir + "/report.txt", std::ios::binary);
        if (rf) rf.write(report.data(), (std::streamsize)report.size());
    }
    if (!opt.dump_ram.empty()) {
        std::ofstream rm(opt.dump_ram, std::ios::binary);
        if (rm) rm.write((const char*)sys.bus.ram, (std::streamsize)kRamSize);
    }
    audio::set_sink(nullptr);
    if (wav_out) {
        const u32 data_sz = (u32)std::min<u64>(wav_bytes, 0x7FFFFFFFu);
        const u32 riff_sz = data_sz + 36u;
        u8 hdr[44] = {'R','I','F','F', 0,0,0,0, 'W','A','V','E', 'f','m','t',' ',
                      16,0,0,0, 1,0, 2,0, 0x80,0xBB,0,0, 0,0xEE,2,0, 4,0, 16,0, 'd','a','t','a', 0,0,0,0};
        std::memcpy(hdr + 4, &riff_sz, 4);
        std::memcpy(hdr + 40, &data_sz, 4);
        wav_out.seekp(0);
        wav_out.write((const char*)hdr, 44);
        wav_out.close();
    }
    if (run.log_file) { std::fclose(run.log_file); run.log_file = nullptr; }

    bool missing_expect = false;
    for (const auto& e : run.expects) if (!e.found) missing_expect = true;
    bool forbid_hit = false;
    for (const auto& e : run.forbids) if (e.found) forbid_hit = true;

    if (opt.quiet) {
        std::string brief;
        size_t state_pos = report.find("\nerrors");
        if (state_pos == std::string::npos) state_pos = report.find("\nscreenshots:");
        if (state_pos == std::string::npos) state_pos = report.find("\nstate:");
        brief = (state_pos == std::string::npos ? report : report.substr(0, state_pos));
        std::printf("%s\nreport: %s/report.txt\n", brief.c_str(), opt.out_dir.c_str());
    } else {
        // Print the report tail (state is long; keep stdout concise).
        size_t state_pos = report.find("\nstate:\n");
        std::printf("\n%s\n", (state_pos == std::string::npos ? report : report.substr(0, state_pos)).c_str());
        std::printf("report: %s/report.txt\n", opt.out_dir.c_str());
    }
    std::fflush(stdout);
    if (abnormal || forbid_hit) return 2;
    if (timed_out) return 3;
    if (missing_expect) return 4;
    return 0;
}
