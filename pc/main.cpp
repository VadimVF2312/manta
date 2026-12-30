// Manta PC runner (development frontend).
//
// On x86-64 hosts the EE core runs in interpreter mode; the AArch64 static
// recompiler is only active when built for an AArch64 target (the Switch build).
// With --no-window (or on a platform without Win32 support) this is a headless
// command line runner suitable for automated tests and CI.
#include "../src/system.h"
#include "../src/loader/elf.h"
#include "../src/loader/iso.h"
#include "../src/ee/cpu.h"
#include "../src/version.h"
#include "window.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------------------------
// Platform hooks. The PC build is interpreted on x86-64 (and has no JIT memory allocator).
// ---------------------------------------------------------------------------------------------
extern "C" bool manta_jit_alloc(u32 size, u8** rw, u8** rx) {
    (void)size; (void)rw; (void)rx;
    return false;
}
extern "C" void manta_jit_publish(u32 offset, u32 size) { (void)offset; (void)size; }
extern "C" void manta_jit_writable(bool writable) { (void)writable; }

namespace {

struct Options {
    std::string elf, iso, dir, log, screenshot;
    std::vector<std::string> guest_args;
    u32 frames = 0;
    bool no_window = false;
    bool stats = false;
    bool trace = false;
    std::string config;
    bool fullscreen = false;
    int scale = 0;
    u32 jit_size = 16u << 20;
};

void usage() {
    std::printf(
        "Manta %s - PS2 static-recompilation runtime (PC development runner)\n"
        "\n"
        "Usage: manta [options] --elf <file> [-- guest args...]\n"
        "       manta [options] --iso <disc image> [-- guest args...]\n"
        "       manta [options] --dir <extracted disc dir> [-- guest args...]\n"
        "\n"
        "Options:\n"
        "  --no-window         run headless (no GUI window)\n"
        "  --frames N          stop after N vblanks\n"
        "  --screenshot FILE   save the last presented frame as a 24-bit BMP\n"
        "  --log FILE          write the emulator log to FILE\n"
        "  --stats             print run statistics to stdout\n"
        "  --config FILE       settings file (default: manta.ini next to the program)\n"
        "  --scale N           window size 640x480 times N for this run\n"
        "  --fullscreen        start in full screen for this run\n"
        "  --trace             verbose log callback to stderr\n"
        "  --jit-size N        recompiler code cache size (AArch64 builds)\n"
        "  --version           print version\n"
        "  --help              show this help\n",
        MANTA_VERSION);
    std::printf(
        "\n"
        "Resolution, aspect ratio, scaling, frame limit and keys are changed in the window menu.\n"
        "F11 or Alt+Enter toggles full screen; Esc leaves full screen, then quits.\n");
}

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

bool parse_u32(const char* s, u32& out) {
    if (!s || !*s) return false;
    char* end = nullptr;
    unsigned long long v = std::strtoull(s, &end, 0);
    if (!end || *end) return false;
    out = (u32)v;
    return true;
}

bool write_bmp(const std::string& path, const std::vector<u32>& px, int w, int h) {
    if (w <= 0 || h <= 0 || px.size() < (size_t)w * h) return false;
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    u32 row = ((u32)w * 3u + 3u) & ~3u;
    u32 data_size = row * (u32)h;
    u8 hdr[54] = {};
    hdr[0] = 'B'; hdr[1] = 'M';
    wr32(hdr + 2, 54 + data_size);
    wr32(hdr + 10, 54);
    wr32(hdr + 14, 40);
    wr32(hdr + 18, (u32)w);
    wr32(hdr + 22, (u32)h);
    wr16(hdr + 26, 1);
    wr16(hdr + 28, 24);
    wr32(hdr + 34, data_size);
    f.write((const char*)hdr, 54);
    std::vector<u8> line(row);
    for (int y = h - 1; y >= 0; y--) {
        std::fill(line.begin(), line.end(), 0);
        for (int x = 0; x < w; x++) {
            u32 c = px[(size_t)y * w + x];
            // gs.out is 0x00RRGGBB; BMP wants B,G,R.
            line[(size_t)x * 3 + 0] = (u8)(c & 0xFF);
            line[(size_t)x * 3 + 1] = (u8)((c >> 8) & 0xFF);
            line[(size_t)x * 3 + 2] = (u8)((c >> 16) & 0xFF);
        }
        f.write((const char*)line.data(), (std::streamsize)row);
    }
    return (bool)f;
}

std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) a++;
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) b--;
    return s.substr(a, b - a);
}

std::string upper(std::string s) {
    for (auto& c : s) c = (char)std::toupper((unsigned char)c);
    return s;
}

// Directory-backed "disc" (extracted ISO) support for PC development.
struct DirDisc {
    std::string root;
    bool read(const std::string& rel, std::vector<u8>& out) const {
        std::string p = rel;
        for (auto& c : p) if (c == '\\') c = '/';
        size_t colon = p.find(':');
        if (colon != std::string::npos && colon < 16) p = p.substr(colon + 1);
        while (!p.empty() && p.front() == '/') p.erase(p.begin());
        size_t semi = p.find(';');
        if (semi != std::string::npos) p.resize(semi);
        std::string full = root + "/" + p;
        if (read_file(full, out)) return true;
        // Case-insensitive fallback: try uppercased and lowercased variants.
        if (read_file(root + "/" + upper(p), out)) return true;
        return false;
    }
    std::string boot_path() const {
        std::vector<u8> cnf;
        if (!read("SYSTEM.CNF", cnf)) return {};
        std::string text((const char*)cnf.data(), cnf.size());
        size_t pos = 0;
        while (pos < text.size()) {
            size_t nl = text.find('\n', pos);
            std::string line = trim(text.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos));
            pos = (nl == std::string::npos) ? text.size() : nl + 1;
            size_t eq = line.find('=');
            if (eq == std::string::npos) continue;
            std::string key = upper(trim(line.substr(0, eq)));
            if (key == "BOOT2" || key == "BOOT") {
                std::string val = trim(line.substr(eq + 1));
                for (auto& c : val) if (c == '\\') c = '/';
                size_t colon = val.find(':');
                if (colon != std::string::npos && colon < 16) val = val.substr(colon + 1);
                while (!val.empty() && val.front() == '/') val.erase(val.begin());
                size_t semi = val.find(';');
                if (semi != std::string::npos) val.resize(semi);
                return val;
            }
        }
        return {};
    }
};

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

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--") {
            for (int k = i + 1; k < argc; k++) opt.guest_args.push_back(argv[k]);
            break;
        }
        if (a == "--help" || a == "-h") { usage(); return 0; }
        if (a == "--version") { std::printf("Manta %s\n", MANTA_VERSION); return 0; }
        if (a == "--elf" && i + 1 < argc) { opt.elf = argv[++i]; continue; }
        if (a == "--iso" && i + 1 < argc) { opt.iso = argv[++i]; continue; }
        if (a == "--dir" && i + 1 < argc) { opt.dir = argv[++i]; continue; }
        if (a == "--log" && i + 1 < argc) { opt.log = argv[++i]; continue; }
        if (a == "--screenshot" && i + 1 < argc) { opt.screenshot = argv[++i]; continue; }
        if ((a == "--no-window" || a == "--headless")) { opt.no_window = true; continue; }
        if (a == "--config" && i + 1 < argc) { opt.config = argv[++i]; continue; }
        if (a == "--fullscreen") { opt.fullscreen = true; continue; }
        if (a == "--stats") { opt.stats = true; continue; }
        if (a == "--trace") { opt.trace = true; continue; }
        if (a == "--frames" && i + 1 < argc) {
            u32 v = 0;
            if (!parse_u32(argv[++i], v)) { std::fprintf(stderr, "bad --frames value\n"); return 2; }
            opt.frames = v;
            continue;
        }
        if (a == "--scale" && i + 1 < argc) { opt.scale = std::max(1, std::atoi(argv[++i])); continue; }
        if (a == "--jit-size" && i + 1 < argc) {
            u32 v = 0;
            if (parse_u32(argv[++i], v)) opt.jit_size = std::max<u32>(v, 1u << 20);
            continue;
        }
        if (!a.empty() && a[0] == '-') {
            std::fprintf(stderr, "unknown option: %s\n", a.c_str());
            usage();
            return 2;
        }
        opt.guest_args.push_back(a);
    }
    if (opt.elf.empty() && opt.iso.empty() && opt.dir.empty()) {
        usage();
        return 1;
    }
    (void)opt.jit_size;
    (void)opt.trace;

    // System holds tens of megabytes (RDRAM, VRAM); keep it off the stack.
    auto sys_holder = std::make_unique<System>();
    System& sys = *sys_holder;
    IsoImage iso;
    iso.set_log([&sys](const std::string& line) { sys.log += line; });
    DirDisc dir;
    std::vector<u8> elf_data;
    std::string guest_argv0;

    // Disc diagnostics collected before the machine starts would otherwise be
    // lost on an early error return, so persist them to --log as well.
    auto flush_early_log = [&]() {
        if (opt.log.empty()) return;
        std::ofstream f(opt.log, std::ios::binary);
        if (f) f.write(sys.log.data(), (std::streamsize)sys.log.size());
    };

    if (!opt.iso.empty()) {
        if (!iso.open(opt.iso)) {
            std::fprintf(stderr, "manta: ISO error: %s\n", iso.error().c_str());
            flush_early_log();
            return 1;
        }
        std::string boot = iso.boot_elf_path();
        if (boot.empty()) {
            std::fprintf(stderr, "manta: cannot boot from ISO: %s\n",
                         iso.error().empty() ? "no boot path in SYSTEM.CNF" : iso.error().c_str());
            flush_early_log();
            return 1;
        }
        if (!iso.load_file(boot, elf_data)) {
            std::fprintf(stderr, "manta: cannot load %s from ISO: %s\n", boot.c_str(), iso.error().c_str());
            flush_early_log();
            return 1;
        }
        guest_argv0 = boot;
        sys.file_loader = [&iso](const std::string& p, std::vector<u8>& out) {
            return iso.load_file(p, out);
        };
        sys.file_range_loader = [&iso](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
            return iso.load_file_range(p, off, size, out);
        };
    } else if (!opt.dir.empty()) {
        dir.root = opt.dir;
        std::string boot = dir.boot_path();
        if (boot.empty()) {
            std::fprintf(stderr, "manta: %s/SYSTEM.CNF has no BOOT2 entry\n", opt.dir.c_str());
            return 1;
        }
        if (!dir.read(boot, elf_data)) {
            std::fprintf(stderr, "manta: cannot load %s from %s\n", boot.c_str(), opt.dir.c_str());
            return 1;
        }
        guest_argv0 = boot;
        sys.file_loader = [&dir](const std::string& p, std::vector<u8>& out) {
            return dir.read(p, out);
        };
    } else {
        if (!read_file(opt.elf, elf_data)) {
            std::fprintf(stderr, "manta: cannot read %s\n", opt.elf.c_str());
            return 1;
        }
        size_t slash = opt.elf.find_last_of("/\\");
        guest_argv0 = (slash == std::string::npos) ? opt.elf : opt.elf.substr(slash + 1);
    }

    u32 entry = 0, gp = 0;
    if (!elf_load_image(sys, elf_data.data(), elf_data.size(), entry, gp)) {
        std::fprintf(stderr, "manta: failed to load ELF\n%s", sys.log.c_str());
        return 1;
    }
    if (opt.trace) {
        sys.log_cb = [](const char* s) { std::fputs(s, stderr); };
        if (!sys.log.empty()) std::fputs(sys.log.c_str(), stderr);
    }

    // Prepare guest argv.
    std::vector<std::string> args;
    args.push_back(guest_argv0);
    for (auto& g : opt.guest_args) args.push_back(g);
    const u32 kArgvTable = 0x00018000u;
    const u32 kArgvStrings = 0x00019000u;
    write_guest_argv(sys, args, kArgvTable, kArgvStrings);
    sys.exec_ps2(entry, gp, (int)args.size(), kArgvTable);

    // Attempt to initialise the recompiler (only succeeds on AArch64 builds).
    ee_jit_init(16u << 20);

    auto t0 = std::chrono::steady_clock::now();

    WindowOptions wo;
    wo.config = opt.config;
    if (wo.config.empty()) {
        const std::string exe = argc > 0 ? argv[0] : "";
        const size_t slash = exe.find_last_of("/\\");
        wo.config = (slash == std::string::npos ? std::string() : exe.substr(0, slash + 1)) + "manta.ini";
    }
    wo.scale = opt.scale;
    wo.fullscreen = opt.fullscreen;
    wo.frames = opt.frames;
    if (!opt.no_window && run_window(sys, wo)) {
        sys.gs_present();
        if (!opt.screenshot.empty()) write_bmp(opt.screenshot, sys.gs.out, sys.gs.out_w, sys.gs.out_h);
    } else {
        // Headless run.
        if (opt.trace || opt.stats || opt.log.size() || opt.screenshot.size()) {
            // keep stderr quiet unless tracing
        }
        u64 start_frames = sys.gs.frame_count;
        u64 slices = 0;
        while (!sys.exit_requested && !sys.halt_cpu) {
            sys.run_slice();
            slices++;
            if (opt.frames && (sys.gs.frame_count - start_frames) >= opt.frames) break;
            if (slices > 2000000000ull) break;
        }
        sys.gs_present();
        if (!opt.screenshot.empty()) {
            if (!write_bmp(opt.screenshot, sys.gs.out, sys.gs.out_w, sys.gs.out_h))
                std::fprintf(stderr, "manta: failed to write screenshot %s\n", opt.screenshot.c_str());
        }
    }

    auto t1 = std::chrono::steady_clock::now();
    double secs = std::chrono::duration<double>(t1 - t0).count();
    if (opt.stats) {
        std::printf("manta: exit=%d code=%d frames=%llu insns=%llu blocks=%llu dma=%llu prims=%llu time=%.3fs\n",
                    sys.exit_requested ? 1 : 0, sys.exit_code, (unsigned long long)sys.gs.frame_count,
                    (unsigned long long)sys.insns_run, (unsigned long long)sys.blocks_run,
                    (unsigned long long)sys.dma_transfers, (unsigned long long)sys.gs_prims, secs);
    }
    if (!opt.log.empty()) {
        std::ofstream f(opt.log, std::ios::binary);
        if (f) f.write(sys.log.data(), (std::streamsize)sys.log.size());
        else std::fprintf(stderr, "manta: cannot write log file %s\n", opt.log.c_str());
    }
    if (opt.trace) std::fprintf(stderr, "manta: exit_requested=%d exit_code=%d halt=%d\n", sys.exit_requested ? 1 : 0, sys.exit_code, sys.halt_cpu ? 1 : 0);
    return sys.exit_requested ? (sys.exit_code & 0xFF) : (sys.halt_cpu ? 1 : 0);
}
