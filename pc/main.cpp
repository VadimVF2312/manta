// Manta PC runner (development frontend).
//
// On x86-64 hosts the EE core runs in interpreter mode; the AArch64 static
// recompiler is only active when built for an AArch64 target (the Switch build).
// With --no-window (or on a platform without Win32 support) this is a headless
// command line runner suitable for automated tests and CI.
#include "../src/system.h"
#include "../src/audio.h"
#include "../src/loader/elf.h"
#include "../src/loader/iso.h"
#include "../src/loader/dir_disc.h"
#include "../src/ee/cpu.h"
#include "../src/version.h"
#include "audio_out.h"
#include "window.h"
#include "launcher.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#if defined(_WIN32) && (defined(_M_X64) || defined(__x86_64__))
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

// ---------------------------------------------------------------------------------------------
// Platform hooks. On x86-64 Windows the native recompiler gets an executable code buffer.
// ---------------------------------------------------------------------------------------------
#if defined(_WIN32) && (defined(_M_X64) || defined(__x86_64__))
static u8* g_pc_jit = nullptr;
extern "C" bool manta_jit_alloc(u32 size, u8** rw, u8** rx) {
    if (g_pc_jit) return false;
    void* p = VirtualAlloc(nullptr, size, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE);
    if (!p) return false;
    g_pc_jit = (u8*)p;
    *rw = g_pc_jit;
    *rx = g_pc_jit;
    return true;
}
extern "C" void manta_jit_publish(u32 offset, u32 size) { (void)offset; (void)size; }
extern "C" void manta_jit_writable(bool writable) { (void)writable; }
#else
extern "C" bool manta_jit_alloc(u32 size, u8** rw, u8** rx) {
    (void)size; (void)rw; (void)rx;
    return false;
}
extern "C" void manta_jit_publish(u32 offset, u32 size) { (void)offset; (void)size; }
extern "C" void manta_jit_writable(bool writable) { (void)writable; }
#endif

namespace {

struct Options {
    std::string elf, iso, dir, log, screenshot, save_dir, audio_dump;
    std::vector<std::string> guest_args;
    u32 frames = 0;
    bool no_window = false;
    bool stats = false;
    bool trace = false;
    bool skip_movies = false;
    std::string config;
    bool fullscreen = false;
    int scale = 0;
    int renderer = -1;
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
        "  --dir DIR           load a disc from an extracted folder (SYSTEM.CNF);\n"
        "                      --extracted/--unpacked are aliases, --iso DIR works too\n"
        "  --no-window         run headless (no GUI window)\n"
        "  --frames N          stop after N vblanks\n"
        "  --screenshot FILE   save the last presented frame as a 24-bit BMP\n"
        "  --skip-movies       tap Start automatically while a video is playing\n"
        "  --save-dir DIR      memory-card save folder (default: saves next to the program)\n"
        "  --log FILE          write the emulator log to FILE\n"
        "  --stats             print run statistics to stdout\n"
        "  --config FILE       settings file (default: manta.ini next to the program)\n"
        "  --scale N           window size 640x480 times N for this run\n"
        "  --fullscreen        start in full screen for this run\n"
        "  --renderer NAME     presentation backend for this run: software (GDI) or opengl (WGL)\n"
        "  --trace             verbose log callback to stderr\n"
        "  --jit-size N        recompiler code cache size (AArch64 builds)\n"
        "  --version           print version\n"
        "  --help              show this help\n",
        MANTA_VERSION);
    std::printf(
        "\n"
        "Resolution, aspect ratio, scaling, renderer, frame limit and keys are changed in the window menu.\n"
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

bool ends_with_ci(const std::string& s, const char* suffix) {
    const size_t n = std::strlen(suffix);
    if (s.size() < n) return false;
    for (size_t i = 0; i < n; i++) {
        char a = s[s.size() - n + i], b = suffix[i];
        if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
        if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
        if (a != b) return false;
    }
    return true;
}

bool existing_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return (bool)f;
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

int manta_main(int argc, char** argv) {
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
        if ((a == "--dir" || a == "--extracted" || a == "--unpacked") && i + 1 < argc) {
            opt.dir = argv[++i];
            continue;
        }
        if (a == "--log" && i + 1 < argc) { opt.log = argv[++i]; continue; }
        if (a == "--screenshot" && i + 1 < argc) { opt.screenshot = argv[++i]; continue; }
        if (a == "--audio-dump" && i + 1 < argc) { opt.audio_dump = argv[++i]; continue; }
        if (a == "--save-dir" && i + 1 < argc) { opt.save_dir = argv[++i]; continue; }
        if ((a == "--no-window" || a == "--headless")) { opt.no_window = true; continue; }
        if (a == "--config" && i + 1 < argc) { opt.config = argv[++i]; continue; }
        if (a == "--fullscreen") { opt.fullscreen = true; continue; }
        if (a == "--stats") { opt.stats = true; continue; }
        if (a == "--trace") { opt.trace = true; continue; }
        if (a == "--skip-movies") { opt.skip_movies = true; continue; }
        if (a == "--frames" && i + 1 < argc) {
            u32 v = 0;
            if (!parse_u32(argv[++i], v)) { std::fprintf(stderr, "bad --frames value\n"); return 2; }
            opt.frames = v;
            continue;
        }
        if (a == "--scale" && i + 1 < argc) { opt.scale = std::max(1, std::atoi(argv[++i])); continue; }
        if (a == "--renderer" && i + 1 < argc) {
            std::string r = argv[++i];
            for (char& c : r) c = (char)std::tolower((unsigned char)c);
            if (r == "software" || r == "gdi" || r == "cpu") opt.renderer = 0;
            else if (r == "opengl" || r == "gl" || r == "wgl") opt.renderer = 1;
            else {
                std::fprintf(stderr, "bad --renderer value (expected software or opengl)\n");
                return 2;
            }
            continue;
        }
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
    // A directory passed to --iso is treated as an extracted disc.
    if (!opt.iso.empty() && opt.dir.empty() && DirDisc::is_directory(opt.iso)) {
        opt.dir = opt.iso;
        opt.iso.clear();
    }
    // Dragging a game onto the executable (or passing its path directly) works too.
    if (opt.elf.empty() && opt.iso.empty() && opt.dir.empty() && !opt.guest_args.empty()) {
        const std::string p = opt.guest_args.front();
        if (DirDisc::is_directory(p)) {
            opt.dir = p;
            opt.guest_args.erase(opt.guest_args.begin());
        } else if (existing_file(p)) {
            if (ends_with_ci(p, ".iso") || ends_with_ci(p, ".img") || ends_with_ci(p, ".bin")) {
                opt.iso = p;
                opt.guest_args.erase(opt.guest_args.begin());
            } else if (ends_with_ci(p, ".elf")) {
                opt.elf = p;
                opt.guest_args.erase(opt.guest_args.begin());
            }
        }
    }
    if (opt.elf.empty() && opt.iso.empty() && opt.dir.empty()) {
#ifdef MANTA_GUI_SUBSYSTEM
        const std::string picked = manta_pc::pick_game_launcher();
        if (picked.empty()) return 0;
        if (DirDisc::is_directory(picked)) opt.dir = picked;
        else opt.iso = picked;
#else
        usage();
        return 1;
#endif
    }
    (void)opt.jit_size;
    (void)opt.trace;

    const std::string exe_dir = manta_pc::exe_dir();
#ifdef MANTA_GUI_SUBSYSTEM
    // GUI builds have no console; keep a log next to the executable for bug reports.
    if (opt.log.empty() && !exe_dir.empty()) opt.log = exe_dir + "manta.log";
#endif

    // System holds tens of megabytes (RDRAM, VRAM); keep it off the stack.
    auto sys_holder = std::make_unique<System>();
    System& sys = *sys_holder;

    // Memory-card persistence: a single card image in the save folder. The virtual card
    // stays in memory and every change is written back through this callback.
    {
        std::filesystem::path save_dir;
        if (!opt.save_dir.empty()) save_dir = std::filesystem::path(opt.save_dir);
        else if (!exe_dir.empty()) save_dir = std::filesystem::path(exe_dir) / "saves";
        else save_dir = std::filesystem::path("saves");
        std::error_code ec;
        std::filesystem::create_directories(save_dir, ec);
        const std::string save_file = (save_dir / "mc0.mcs").string();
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
    // Keep the established English diagnostics on stderr (tests and logs depend on
    // them) and show a friendlier message box for the GUI build.
    auto report_error = [&](const std::string& console_msg, const std::string& gui_msg) {
        std::fprintf(stderr, "manta: %s\n", console_msg.c_str());
        flush_early_log();
        if (!opt.no_window) manta_pc::show_error(gui_msg);
    };

    if (!opt.iso.empty()) {
        if (!iso.open(opt.iso)) {
            report_error("ISO error: " + iso.error(),
                         "Не удалось открыть образ диска:\n" + iso.error());
            return 1;
        }
        std::string boot = iso.boot_elf_path();
        if (boot.empty()) {
            const std::string why = iso.error().empty() ? "no boot path in SYSTEM.CNF" : iso.error();
            report_error("cannot boot from ISO: " + why,
                         "Не удалось определить загрузочный файл в образе:\n" + why);
            return 1;
        }
        if (!iso.load_file(boot, elf_data)) {
            report_error("cannot load " + boot + " from ISO: " + iso.error(),
                         "Не удалось загрузить " + boot + " из образа:\n" + iso.error());
            return 1;
        }
        guest_argv0 = boot;
        sys.file_loader = [&iso](const std::string& p, std::vector<u8>& out) {
            return iso.load_file(p, out);
        };
        sys.file_range_loader = [&iso](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
            return iso.load_file_range(p, off, size, out);
        };
        sys.file_size_loader = [&iso](const std::string& p, u64& out) {
            return iso.file_size(p, out);
        };
    } else if (!opt.dir.empty()) {
        dir.root = opt.dir;
        std::string boot = dir.boot_path();
        if (boot.empty()) {
            report_error(opt.dir + "/SYSTEM.CNF has no BOOT2 entry",
                         "В папке нет SYSTEM.CNF с записью BOOT2:\n" + opt.dir);
            return 1;
        }
        if (!dir.read(boot, elf_data)) {
            report_error("cannot load " + boot + " from " + opt.dir,
                         "Не удалось загрузить " + boot + " из папки:\n" + opt.dir);
            return 1;
        }
        guest_argv0 = boot;
        sys.file_loader = [&dir](const std::string& p, std::vector<u8>& out) {
            return dir.read(p, out);
        };
        sys.file_range_loader = [&dir](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
            return dir.read_range(p, off, size, out);
        };
        sys.file_size_loader = [&dir](const std::string& p, u64& out) {
            return dir.file_size(p, out);
        };
    } else {
        if (!read_file(opt.elf, elf_data)) {
            report_error("cannot read " + opt.elf,
                         "Не удалось прочитать ELF-файл:\n" + opt.elf);
            return 1;
        }
        size_t slash = opt.elf.find_last_of("/\\");
        guest_argv0 = (slash == std::string::npos) ? opt.elf : opt.elf.substr(slash + 1);
    }

    u32 entry = 0, gp = 0;
    if (!elf_load_image(sys, elf_data.data(), elf_data.size(), entry, gp)) {
        report_error("failed to load ELF\n" + sys.log,
                     "Не удалось загрузить ELF-образ:\n" + sys.log);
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
    sys.pad.skip_movies = opt.skip_movies;

    manta_pc::AudioOut audio_out;
    if (!opt.no_window) audio_out.open();
    std::ofstream wav_out;
    u64 wav_bytes = 0;
    if (!opt.audio_dump.empty()) {
        wav_out.open(opt.audio_dump, std::ios::binary | std::ios::trunc);
        if (wav_out) {
            u8 hdr[44]{};
            wav_out.write((const char*)hdr, 44);
        }
    }
    audio::set_sink([&](const s16* pcm, size_t frames) {
        if (audio_out.is_open()) audio_out.push(pcm, frames);
        if (wav_out) {
            const size_t nbytes = frames * 4u;
            wav_out.write((const char*)pcm, (std::streamsize)nbytes);
            wav_bytes += nbytes;
        }
    });

    auto t0 = std::chrono::steady_clock::now();

    WindowOptions wo;
    wo.config = opt.config;
    if (wo.config.empty()) wo.config = exe_dir + "manta.ini";
    wo.scale = opt.scale;
    wo.fullscreen = opt.fullscreen;
    wo.renderer = opt.renderer;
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
    audio::set_sink(nullptr);
    audio_out.close();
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

#ifndef MANTA_GUI_SUBSYSTEM
int main(int argc, char** argv) { return manta_main(argc, argv); }
#endif
