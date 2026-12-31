// Temporary diagnostic: run an ISO and report where the EE is spending time.
#include "system.h"
#include "loader/elf.h"
#include "loader/iso.h"
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <algorithm>

extern "C" bool manta_jit_alloc(u32, u8**, u8**) { return false; }
extern "C" void manta_jit_publish(u32, u32) {}
extern "C" void manta_jit_writable(bool) {}

static void write_guest_argv(System& sys, const std::vector<std::string>& args, u32 ptr_table, u32 str_area) {
    u32 sp = str_area;
    for (size_t i = 0; i < args.size() && i < 16; i++) {
        sys.bus.write32(ptr_table + (u32)i * 4, sp);
        for (size_t k = 0; k <= args[i].size(); k++)
            sys.bus.write8(sp + (u32)k, k < args[i].size() ? (u8)args[i][k] : 0);
        sp += (u32)args[i].size() + 1;
        sp = (sp + 3) & ~3u;
    }
}

static FILE* g_stream_log = nullptr;

struct PadScriptEvent { u64 from = 0, to = 0; u16 mask = 0; };
static std::vector<PadScriptEvent> g_pad_script;

static void parse_pad_script() {
    const char* env = std::getenv("MANTA_PAD_SCRIPT");
    if (!env || !*env) env = "250-260:4000";  // default diagnostic: tap Cross
    std::string s(env);
    size_t pos = 0;
    while (pos < s.size()) {
        size_t semi = s.find(';', pos);
        std::string item = s.substr(pos, semi == std::string::npos ? std::string::npos : semi - pos);
        pos = (semi == std::string::npos) ? s.size() : semi + 1;
        if (item.empty()) continue;
        size_t colon = item.find(':');
        if (colon == std::string::npos) continue;
        std::string range = item.substr(0, colon), mask = item.substr(colon + 1);
        PadScriptEvent ev;
        size_t dash = range.find('-');
        ev.from = (u64)strtoull(range.substr(0, dash).c_str(), nullptr, 10);
        ev.to = (dash == std::string::npos) ? ev.from : (u64)strtoull(range.substr(dash + 1).c_str(), nullptr, 10);
        ev.mask = (u16)strtoul(mask.c_str(), nullptr, 16);
        g_pad_script.push_back(ev);
    }
}

static void apply_pad_script(System& sys) {
    u16 btns = 0;
    u64 f = sys.gs.frame_count;
    for (const auto& ev : g_pad_script) {
        if (f >= ev.from && f <= ev.to) btns |= ev.mask;
    }
    sys.pad.buttons = btns;
}

int main(int argc, char** argv) {
    if (argc < 2) { std::printf("usage: diag_getaway <iso> [max_slices]\n"); return 2; }
    auto sys_holder = std::make_unique<System>();
    System& sys = *sys_holder;
    if (!g_stream_log) g_stream_log = std::fopen("tests\\diag_stream.log", "wb");
    if (g_stream_log) {
        sys.log_cb = [](const char* line) {
            if (g_stream_log) std::fputs(line, g_stream_log);
        };
    }
    IsoImage iso;
    iso.set_log([&sys](const std::string& line) { sys.log += line; });
    if (!iso.open(argv[1])) { std::printf("open failed: %s\n", iso.error().c_str()); return 1; }
    std::string boot = iso.boot_elf_path();
    std::printf("boot=%s\n", boot.c_str());
    std::vector<u8> data;
    if (!iso.load_file(boot, data)) { std::printf("load failed: %s\n", iso.error().c_str()); return 1; }
    sys.file_loader = [&iso](const std::string& p, std::vector<u8>& out) { return iso.load_file(p, out); };
    sys.file_range_loader = [&iso](const std::string& p, u64 off, u64 size, std::vector<u8>& out) {
        return iso.load_file_range(p, off, size, out);
    };
    sys.file_size_loader = [&iso](const std::string& p, u64& out) {
        return iso.file_size(p, out);
    };
    u32 entry = 0, gp = 0;
    if (!elf_load_image(sys, data.data(), data.size(), entry, gp)) { std::printf("elf failed\n%s", sys.log.c_str()); return 1; }
    std::vector<std::string> args;
    args.push_back(boot);
    write_guest_argv(sys, args, 0x18000, 0x19000);
    sys.exec_ps2(entry, gp, 1, 0x18000);
    ee_jit_init(16u << 20);
    std::printf("entry=%08x gp=%08x\n", entry, gp);
    std::printf("%s\n", sys.log.c_str());
    if (argc > 4 && std::string(argv[3]) == "state") {
        long n = atol(argv[2]);
        parse_pad_script();
        for (long s = 0; s < n && !sys.exit_requested && !sys.halt_cpu; s++) {
            apply_pad_script(sys);
            sys.run_slice();
        }
        std::printf("state slices=%ld frame=%llu thr=%u pc=%08x ra=%08x sp=%08x in_irq=%d idle=%d\n",
                    n, (unsigned long long)sys.gs.frame_count, sys.current_thread, sys.cpu.pc,
                    gpr32(sys.cpu, 31), gpr32(sys.cpu, 29), sys.in_irq ? 1 : 0, sys.idle ? 1 : 0);
        std::printf("gif stat=%08x ctrl=%08x mode=%08x in_packet=%d have_tag_lo=%d have_data_lo=%d nloop=%u nreg=%u flg=%u loop_left=%u reg_pos=%d trace_seq=%u\n",
                    sys.gif.stat, sys.gif.ctrl, sys.gif.mode, sys.gif.in_packet ? 1 : 0,
                    sys.gif.have_tag_lo ? 1 : 0, sys.gif.have_data_lo ? 1 : 0,
                    sys.gif.nloop, sys.gif.nreg, sys.gif.flg, sys.gif.loop_left, sys.gif.reg_pos,
                    sys.gif.trace_seq);
        for (int i = 0; i < 8; i++) {
            auto& t = sys.gif.trace[(sys.gif.trace_seq + i) & 7];
            if (!t.lo && !t.hi) continue;
            std::printf("  gif trace[%u]: lo=%016llx hi=%016llx qwords=%u finished=%d\n",
                        (sys.gif.trace_seq + i) & 7, (unsigned long long)t.lo,
                        (unsigned long long)t.hi, t.qwords, t.finished ? 1 : 0);
        }
        for (int v = 0; v < 2; v++) {
            auto& f = sys.vif[v];
            std::printf("vif%d stat=%08x err=%08x mark=%08x cycle=%08x mode=%08x num=%08x code=%08x itops=%08x itop=%08x state=%u data_left=%u cmd=%08x\n",
                        v, f.stat, f.err, f.mark, f.cycle, f.mode, f.num, f.code, f.itops, f.itop,
                        f.state, f.data_left, f.cmd);
        }
        for (int ch = 0; ch < 10; ch++) {
            auto& c = sys.dmac[ch];
            if (c.chcr || c.madr || c.qwc || c.tadr)
                std::printf("dmac%d chcr=%08x madr=%08x qwc=%08x tadr=%08x\n", ch, c.chcr, c.madr, c.qwc, c.tadr);
        }
        for (auto& t : sys.threads) {
            std::printf("thread %u status=%u wait=%u/%u prio=%u pc=%08x ra=%08x sp=%08x\n",
                        t.id, (u32)t.status, (u32)t.wait_type, t.wait_id, (u32)t.priority,
                        t.ctx.pc, gpr32(t.ctx, 31), gpr32(t.ctx, 29));
        }
        std::printf("gs frame=%llu prims=%llu out_w=%d out_h=%d\n", (unsigned long long)sys.gs.frame_count,
                    (unsigned long long)sys.gs_prims, sys.gs.out_w, sys.gs.out_h);
        for (int i = 0; i < 32; i++) {
            auto& d = sys.dma_dbg[(sys.dma_dbg_seq + i) & 31];
            if (!d.ch && !d.tadr) continue;
            std::printf("  dmatag[%u] ch=%u tadr=%08x madr=%08x qwc=%x id=%u lo=%016llx hi=%016llx\n",
                        (sys.dma_dbg_seq + i) & 31, d.ch, d.tadr, d.madr, d.qwc, d.id,
                        (unsigned long long)d.lo, (unsigned long long)d.hi);
        }
        if (sys.gif.in_packet) {
            u32 base = (sys.dmac[2].tadr & 0x01FFFFFFu);
            base = (base & ~0xFu) - 0x40;
            for (u32 a = base; a < base + 0x180; a += 16) {
                std::printf("  mem %08x: %08x %08x %08x %08x\n", a,
                            sys.bus.read32(a), sys.bus.read32(a + 4),
                            sys.bus.read32(a + 8), sys.bus.read32(a + 12));
            }
        }
        return 0;
    }
    if (argc > 4 && std::string(argv[4]) == "dump") {
        u32 lo = argc > 6 ? (u32)strtoul(argv[5], nullptr, 16) : 0x44fc00u;
        u32 hi = argc > 6 ? (u32)strtoul(argv[6], nullptr, 16) : 0x450080u;
        std::printf("--- mem %08x..%08x ---\n", lo, hi);
        for (u32 a = lo; a < hi; a += 4) std::printf("%08x: %08x\n", a, sys.bus.read32(a));
        return 0;
    }
    if (argc > 4 && std::string(argv[4]) == "ramdump") {
        const char* path = argc > 5 ? argv[5] : "ram.bin";
        FILE* f = std::fopen(path, "wb");
        if (!f) return 1;
        std::fwrite(sys.bus.ram, 1, 0x02000000u, f);
        std::fclose(f);
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "traceat") {
        long n = atol(argv[2]);
        int steps = atoi(argv[4]);
        for (long s = 0; s < n && !sys.exit_requested && !sys.halt_cpu; s++) sys.run_slice();
        std::printf("--- traceat: slices=%ld frame=%llu thr=%u pc=%08x ---\n",
                    n, (unsigned long long)sys.gs.frame_count, sys.current_thread, sys.cpu.pc);
        for (int i = 0; i < steps && !sys.exit_requested && !sys.halt_cpu; i++) {
            u32 pc = sys.cpu.pc;
            u32 insn = sys.bus.read32(pc);
            std::printf("I %d pc=%08x insn=%08x ra=%08x sp=%08x v0=%08x v1=%08x a0=%08x a1=%08x a2=%08x a3=%08x t0=%08x t1=%08x t2=%08x s0=%08x s1=%08x s2=%08x s3=%08x fp=%08x thr=%u irq=%d stop=%x\n",
                        i, pc, insn, gpr32(sys.cpu, 31), gpr32(sys.cpu, 29), gpr32(sys.cpu, 2),
                        gpr32(sys.cpu, 3), gpr32(sys.cpu, 4), gpr32(sys.cpu, 5), gpr32(sys.cpu, 6), gpr32(sys.cpu, 7),
                        gpr32(sys.cpu, 8), gpr32(sys.cpu, 9), gpr32(sys.cpu, 10),
                        gpr32(sys.cpu, 16), gpr32(sys.cpu, 17), gpr32(sys.cpu, 18), gpr32(sys.cpu, 19),
                        gpr32(sys.cpu, 30), sys.current_thread, sys.in_irq ? 1 : 0, sys.cpu.stop);
            ee_step(sys.cpu);
            if (sys.exit_requested || sys.halt_cpu) break;
            if (sys.cpu.stop) {
                sys.handle_stop();
                if (sys.exit_requested || sys.halt_cpu) break;
                std::printf("  STOP -> pc=%08x ra=%08x sp=%08x v0=%08x thr=%u irq=%d\n",
                            sys.cpu.pc, gpr32(sys.cpu, 31), gpr32(sys.cpu, 29), gpr32(sys.cpu, 2),
                            sys.current_thread, sys.in_irq ? 1 : 0);
            }
        }
        return 0;
    }
    if (argc > 3 && std::string(argv[3]) == "pcsample") {
        long n = atol(argv[2]);
        int budget = argc > 4 ? atoi(argv[4]) : 1024;
        sys.slice_budget = (u32)budget;
        std::map<std::pair<u32, u32>, long> hist;
        for (long s = 0; s < n && !sys.exit_requested && !sys.halt_cpu; s++) {
            sys.run_slice();
            if (!sys.in_irq) hist[{sys.current_thread, sys.cpu.pc}]++;
        }
        std::vector<std::pair<long, std::pair<u32, u32>>> rows;
        for (auto& kv : hist) rows.push_back({kv.second, kv.first});
        std::sort(rows.begin(), rows.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        std::printf("pcsample slices=%ld budget=%d frame=%llu\n", n, budget, (unsigned long long)sys.gs.frame_count);
        for (size_t i = 0; i < rows.size() && i < 60; i++)
            std::printf("  thr=%u pc=%08x count=%ld\n", rows[i].second.first, rows[i].second.second, rows[i].first);
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "shots") {
        std::vector<u64> targets;
        for (int i = 4; i < argc; i++) targets.push_back((u64)atoll(argv[i]));
        std::sort(targets.begin(), targets.end());
        long stop_max = atol(argv[2]);
        parse_pad_script();
        size_t ti = 0;
        for (long s = 0; s < stop_max && !sys.exit_requested && !sys.halt_cpu && ti < targets.size(); s++) {
            apply_pad_script(sys);
            sys.run_slice();
            while (ti < targets.size() && sys.gs.frame_count >= targets[ti]) {
                u64 t = targets[ti++];
                sys.gs_present();
                size_t nz = 0, colored = 0;
                for (u32 px : sys.gs.out) { if (px) nz++; if ((px & 0xFF) || ((px >> 8) & 0xFF)) colored++; }
                char path[128];
                std::snprintf(path, sizeof(path), "tests\\research\\shot_%llu.ppm", (unsigned long long)t);
                if (FILE* pf = std::fopen(path, "wb"); pf && !sys.gs.out.empty()) {
                    std::fprintf(pf, "P6\n%d %d\n255\n", sys.gs.out_w, sys.gs.out_h);
                    for (u32 px : sys.gs.out) { u8 rgb[3] = {(u8)(px >> 16), (u8)(px >> 8), (u8)px}; std::fwrite(rgb, 1, 3, pf); }
                    std::fclose(pf);
                }
                std::snprintf(path, sizeof(path), "tests\\research\\vram_%llu.bin", (unsigned long long)t);
                if (FILE* vf = std::fopen(path, "wb"); vf && sys.gs.vram) {
                    std::fwrite(sys.gs.vram, 1, kGsVramSize, vf);
                    std::fclose(vf);
                }
                std::printf("shot target=%llu frame=%llu size=%dx%d nonzero=%zu colored=%zu draws=%llu csc=%d ipu_cmd=%llu ipu_ctrl=%08x pc=%08x thr=%u logsize=%zu\n",
                            (unsigned long long)t, (unsigned long long)sys.gs.frame_count, sys.gs.out_w, sys.gs.out_h,
                            nz, colored, (unsigned long long)sys.gs_prims, (int)sys.ipu.csc_frames,
                            (unsigned long long)sys.ipu.commands, sys.ipu.ctrl,
                            sys.cpu.pc, sys.current_thread, sys.log.size());
                if (ti == targets.size()) {
                    std::printf("regs:");
                    for (int r = 0; r < 32; r++) std::printf(" r%d=%08x", r, gpr32(sys.cpu, r));
                    std::printf("\n");
                    u32 spw = gpr32(sys.cpu, 29);
                    std::printf("stack @%08x:", spw);
                    for (u32 k = 0; k < 0x80; k += 4) std::printf(" %08x", sys.bus.read32(spw + k));
                    std::printf("\n");
                    u32 s1 = gpr32(sys.cpu, 17);
                    u32 obj = sys.bus.read32(s1 + 0x858);
                    std::printf("s1=%08x obj858=%08x", s1, obj);
                    if (obj) {
                        for (u32 k = 0; k < 0x60; k += 4) std::printf(" [%02x]=%08x", k, sys.bus.read32(obj + k));
                    }
                    std::printf("\n");
                }
                std::fflush(stdout);
            }
        }
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "stopframe") {
        u64 target = (u64)atoll(argv[4]);
        long stop_max = atol(argv[2]);
        parse_pad_script();
        for (long s = 0; s < stop_max && !sys.exit_requested && !sys.halt_cpu && sys.gs.frame_count < target; s++) {
            apply_pad_script(sys);
            sys.run_slice();
        }
        sys.gs_present();
        size_t nz = 0, colored = 0;
        for (u32 px : sys.gs.out) { if (px) nz++; if ((px & 0xFF) || ((px >> 8) & 0xFF)) colored++; }
        size_t vnz = 0;
        if (sys.gs.vram) for (u32 i = 0; i < kGsVramSize / 4; i++) if (((const u32*)sys.gs.vram)[i]) vnz++;
        std::printf("stopframe target=%llu frame=%llu shot=%dx%d nonzero=%zu colored=%zu first=%08x last=%08x draws=%llu vnz=%zu vram_ok=%d\n",
                    (unsigned long long)target, (unsigned long long)sys.gs.frame_count,
                    sys.gs.out_w, sys.gs.out_h, nz, colored,
                    sys.gs.out.empty() ? 0 : sys.gs.out.front(), sys.gs.out.empty() ? 0 : sys.gs.out.back(),
                    (unsigned long long)sys.gs_prims, vnz, (const void*)sys.gs.vram == (const void*)sys.vram ? 1 : 0);
        std::printf("ipu commands=%llu busy=%d in=%zu pos=%zu out=%zu out_pos=%zu cmd=%08x ctrl=%08x\n",
                    (unsigned long long)sys.ipu.commands, sys.ipu.busy ? 1 : 0, sys.ipu.in.size(), sys.ipu.pos,
                    sys.ipu.out.size(), sys.ipu.out_pos, sys.ipu.cmd, sys.ipu.ctrl);
        std::printf("gs disp1=%016llx fb1=%016llx disp2=%016llx fb2=%016llx frame0=%016llx frame1=%016llx pmode=%llx smode2=%llx scissor0=%016llx frame_draw=%08x\n",
                    (unsigned long long)sys.gs.display1, (unsigned long long)sys.gs.dispfb1,
                    (unsigned long long)sys.gs.display2, (unsigned long long)sys.gs.dispfb2,
                    (unsigned long long)sys.gs.frame[0], (unsigned long long)sys.gs.frame[1],
                    (unsigned long long)sys.gs.pmode, (unsigned long long)sys.gs.smode2,
                    (unsigned long long)sys.gs.scissor[0], sys.gs.draw_fb);
        if (FILE* pf = std::fopen("tests\\shot.ppm", "wb"); pf && !sys.gs.out.empty()) {
            std::fprintf(pf, "P6\n%d %d\n255\n", sys.gs.out_w, sys.gs.out_h);
            for (u32 px : sys.gs.out) { u8 rgb[3] = {(u8)(px >> 16), (u8)(px >> 8), (u8)px}; std::fwrite(rgb, 1, 3, pf); }
            std::fclose(pf);
        }
        if (argc > 5 && sys.gs.vram) {
            if (FILE* vf = std::fopen(argv[5], "wb")) {
                std::fwrite(sys.gs.vram, 1, kGsVramSize, vf);
                std::fclose(vf);
            }
        }
        if (argc > 6) {
            if (FILE* rf = std::fopen(argv[6], "wb")) {
                std::fwrite(sys.bus.ram, 1, kRamSize, rf);
                std::fclose(rf);
            }
        }
        return 0;
    }
    if (argc > 3 && std::string(argv[3]) == "pchist") {
        long max_slices = atol(argv[2]);
        u64 f0 = argc > 4 ? (u64)atoll(argv[4]) : 0;
        u64 f1 = argc > 5 ? (u64)atoll(argv[5]) : f0;
        std::map<u32, long> hist;
        std::map<u32, long> calls;
        sys.pc_hook = [&](EeCpu& c, u32 pc) {
            if (sys.current_thread != 1 || sys.in_irq) return;
            u64 f = sys.gs.frame_count;
            if (f < f0 || f > f1) return;
            hist[pc]++;
            u32 insn = sys.bus.read32(pc);
            if ((insn >> 26) == 3) {
                u32 tgt = ((pc + 4) & 0xF0000000u) | ((insn & 0x03FFFFFFu) << 2);
                calls[tgt]++;
            }
        };
        for (long s = 0; s < max_slices && !sys.exit_requested && !sys.halt_cpu; s++) sys.run_slice();
        std::vector<std::pair<long, u32>> rows;
        for (auto& kv : hist) rows.push_back({kv.second, kv.first});
        std::sort(rows.begin(), rows.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        std::printf("pchist slices=%ld f=%llu..%llu frame=%llu total=%zu\n", max_slices, (unsigned long long)f0, (unsigned long long)f1, (unsigned long long)sys.gs.frame_count, rows.size());
        for (size_t i = 0; i < rows.size() && i < 80; i++) std::printf("  pc=%08x count=%ld\n", rows[i].second, rows[i].first);
        std::vector<std::pair<long, u32>> crows;
        for (auto& kv : calls) crows.push_back({kv.second, kv.first});
        std::sort(crows.begin(), crows.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        std::printf("calls total=%zu\n", crows.size());
        for (size_t i = 0; i < crows.size() && i < 100; i++) std::printf("  jal=%08x count=%ld\n", crows[i].second, crows[i].first);
        return 0;
    }
    if (argc > 6 && std::string(argv[3]) == "hitlog") {
        long max_slices = atol(argv[2]);
        int budget = atoi(argv[4]);
        u32 target = (u32)strtoul(argv[5], nullptr, 16);
        u64 f0 = (u64)atoll(argv[6]);
        u64 f1 = argc > 7 ? (u64)atoll(argv[7]) : f0;
        int max_hits = argc > 8 ? atoi(argv[8]) : 16;
        sys.slice_budget = (u32)budget;
        long hits = 0;
        sys.pc_hook = [&](EeCpu& c, u32 pc) {
            if (pc != target) return;
            u64 f = sys.gs.frame_count;
            if (f < f0 || f > f1) return;
            if (hits < max_hits) {
                auto g = [&](int r) { return gpr32(c, r); };
                std::printf("hit f=%llu thr=%u pc=%08x ra=%08x sp=%08x a0=%08x a1=%08x a2=%08x a3=%08x t0=%08x t1=%08x t2=%08x t3=%08x s0=%08x s1=%08x s2=%08x\n",
                            f, sys.current_thread, pc, g(31), g(29), g(4), g(5), g(6), g(7),
                            g(8), g(9), g(10), g(11), g(16), g(17), g(18));
            }
            hits++;
        };
        for (long s = 0; s < max_slices && !sys.exit_requested && !sys.halt_cpu; s++) sys.run_slice();
        std::printf("hitlog target=%08x f=%llu..%llu total=%ld frame=%llu\n", target,
                    (unsigned long long)f0, (unsigned long long)f1, hits,
                    (unsigned long long)sys.gs.frame_count);
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "watch") {
        // Poll a guest word in small slices and report every change.
        u32 addr = (u32)strtoul(argv[4], nullptr, 16);
        int budget = argc > 5 ? atoi(argv[5]) : 256;
        long max_iters = argc > 2 ? atol(argv[2]) : 5000;
        u32 prev = sys.bus.read32(addr);
        std::printf("watch %08x start=%08x\n", addr, prev);
        for (long s = 0; s < max_iters && !sys.exit_requested && !sys.halt_cpu; s++) {
            sys.slice_budget = (u32)budget;
            sys.run_slice();
            u32 v = sys.bus.read32(addr);
            if (v != prev) {
                u32 spw = gpr32(sys.cpu, 29);
                std::printf("watch %08x: %08x -> %08x iter=%ld frame=%llu thr=%u pc=%08x ra=%08x sp=%08x stack:",
                            addr, prev, v, s, (unsigned long long)sys.gs.frame_count,
                            sys.current_thread, sys.cpu.pc, gpr32(sys.cpu, 31), spw);
                for (u32 k = 0; k < 0x140; k += 4) std::printf(" %08x", sys.bus.read32(spw + k));
                std::printf("\n");
                std::fflush(stdout);
                prev = v;
            }
        }
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "breakpc") {
        u32 target = (u32)strtoul(argv[4], nullptr, 16);
        long max_iters = argc > 5 ? atol(argv[5]) : 20000000;
        sys.slice_budget = 1;
        for (long s = 0; s < max_iters && !sys.exit_requested && !sys.halt_cpu; s++) {
            if (sys.cpu.pc == target && !sys.in_irq) {
                u32 spw = gpr32(sys.cpu, 29);
                std::printf("breakpc %08x hit iter=%ld frame=%llu thr=%u ra=%08x sp=%08x r4=%08x r5=%08x r6=%08x r7=%08x\n",
                            target, s, (unsigned long long)sys.gs.frame_count, sys.current_thread,
                            gpr32(sys.cpu, 31), spw, gpr32(sys.cpu, 4), gpr32(sys.cpu, 5),
                            gpr32(sys.cpu, 6), gpr32(sys.cpu, 7));
                for (u32 a = spw; a < spw + 0x200; a += 4) {
                    u32 v = sys.bus.read32(a);
                    if (v >= 0x100000 && v < 0x600000)
                        std::printf("  stack[%08x] = %08x\n", a, v);
                }
                return 0;
            }
            sys.run_slice();
        }
        std::printf("breakpc %08x not hit (pc=%08x)\n", target, sys.cpu.pc);
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "slicetrace") {
        long from = atol(argv[4]);
        long to = argc > 5 ? atol(argv[5]) : from + 50;
        int budget = argc > 6 ? atoi(argv[6]) : 1024;
        sys.slice_budget = (u32)budget;
        for (long s = 0; s <= to && !sys.exit_requested && !sys.halt_cpu; s++) {
            if (s >= from) {
                std::printf("slice=%ld thr=%u pc=%08x ra=%08x c0=%08x d8=%u d4=%u flag=%u frame=%llu\n",
                            s, sys.current_thread, sys.cpu.pc, gpr32(sys.cpu, 31),
                            sys.bus.read32(0x4aa2c0), sys.bus.read32(0x4aa2d8),
                            sys.bus.read32(0x4aa2d4), sys.bus.read32(0x4aaa98),
                            (unsigned long long)sys.gs.frame_count);
            }
            sys.run_slice();
        }
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "ramfile") {
        long n = atol(argv[2]);
        for (long s = 0; s < n && !sys.exit_requested && !sys.halt_cpu; s++) sys.run_slice();
        FILE* f = std::fopen(argv[4], "wb");
        if (!f) return 1;
        std::fwrite(sys.bus.ram, 1, 0x02000000u, f);
        std::fclose(f);
        std::printf("ramfile frames=%llu pc=%08x\n", (unsigned long long)sys.gs.frame_count, sys.cpu.pc);
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "rundump") {
        long n = atol(argv[2]);
        for (long s = 0; s < n && !sys.exit_requested && !sys.halt_cpu; s++) sys.run_slice();
        std::printf("rundump after %ld slices: frame=%llu thr=%u pc=%08x ra=%08x sp=%08x\n",
                    n, (unsigned long long)sys.gs.frame_count, sys.current_thread, sys.cpu.pc,
                    gpr32(sys.cpu, 31), gpr32(sys.cpu, 29));
        for (int k = 0; k < 32; k++) std::printf("r%02d=%08x%c", k, gpr32(sys.cpu, k), (k % 4) == 3 ? '\n' : ' ');
        for (int i = 4; i + 1 < argc; i += 2) {
            u32 lo = (u32)strtoul(argv[i], nullptr, 16);
            u32 hi = (u32)strtoul(argv[i + 1], nullptr, 16);
            std::printf("--- mem %08x..%08x ---\n", lo, hi);
            for (u32 a = lo; a < hi; a += 4) std::printf("%08x: %08x\n", a, sys.bus.read32(a));
        }
        sys.dump_threads();
        std::printf("--- log tail ---\n%s\n", sys.log.size() > 8000 ? sys.log.substr(sys.log.size() - 8000).c_str() : sys.log.c_str());
        return 0;
    }
    if (argc > 4 && std::string(argv[3]) == "fstrace") {
        long n = atol(argv[2]);
        int budget = atoi(argv[4]);
        u32 f_lo = argc > 5 ? (u32)atoi(argv[5]) : 22;
        u32 f_hi = argc > 6 ? (u32)atoi(argv[6]) : 26;
        sys.slice_budget = (u32)budget;
        sys.pc_hook = [&sys, f_lo, f_hi](EeCpu& c, u32 pc) {
            u64 f = sys.gs.frame_count;
            if (f < f_lo || f > f_hi) return;
            auto g = [&](int r) { return gpr32(c, r); };
            u32 c0 = sys.bus.read32(0x4aa2c0), d4 = sys.bus.read32(0x4aa2d4);
            u32 d8 = sys.bus.read32(0x4aa2d8), dc = sys.bus.read32(0x4aa2dc);
            u32 fl = sys.bus.read32(0x4aaa98);
            switch (pc) {
                case 0x251260:
                case 0x251318:
                case 0x2513c8:
                case 0x251400:
                    sys.logf("[fs] f=%llu pc=%08x ENTER thr=%u a0=%08x a1=%08x a2=%08x a3=%08x t0=%08x c0=%08x d4=%u d8=%u dc=%08x fl=%u\n",
                             (unsigned long long)f, pc, sys.current_thread, g(4), g(5), g(6), g(7), g(8), c0, d4, d8, dc, fl);
                    break;
                case 0x251620:
                    sys.logf("[fs] f=%llu enqueue a0=%08x a1=%08x cb=%08x arg=%08x d8=%u\n",
                             (unsigned long long)f, g(4), g(5), g(6), g(7), d8);
                    break;
                case 0x251670: {
                    u32 e = g(4);
                    sys.logf("[fs] f=%llu complete e=%08x [a0=%08x a1=%08x cb=%08x arg=%08x extra=%08x] c0=%08x d4=%u d8=%u thr=%u\n",
                             (unsigned long long)f, e, sys.bus.read32(e), sys.bus.read32(e + 4),
                             sys.bus.read32(e + 8), sys.bus.read32(e + 0xc), sys.bus.read32(e + 0x10),
                             c0, d4, d8, sys.current_thread);
                    break;
                }
                case 0x251528: {
                    u32 e = g(4);
                    sys.logf("[fs] f=%llu render-cb e=%08x [a0=%08x a1=%08x cb=%08x arg=%08x extra=%08x] c0=%08x d4=%u d8=%u\n",
                             (unsigned long long)f, e, sys.bus.read32(e), sys.bus.read32(e + 4),
                             sys.bus.read32(e + 8), sys.bus.read32(e + 0xc), sys.bus.read32(e + 0x10),
                             c0, d4, d8);
                    break;
                }
                case 0x2514b0:
                    sys.logf("[fs] f=%llu upload-cb a0=%08x c0=%08x d4=%u d8=%u\n",
                             (unsigned long long)f, g(4), c0, d4, d8);
                    break;
                case 0x251438:
                    sys.logf("[fs] f=%llu barrier-cb c0=%08x d4=%u d8=%u thr=%u\n",
                             (unsigned long long)f, c0, d4, d8, sys.current_thread);
                    break;
                case 0x251478:
                    sys.logf("[fs] f=%llu 2553c0-cb a0=%08x d4=%u d8=%u\n",
                             (unsigned long long)f, g(4), d4, d8);
                    break;
                case 0x251110:
                    sys.logf("[fs] f=%llu 251110(arg=%08x) c0=%08x d4=%u d8=%u thr=%u\n",
                             (unsigned long long)f, g(4), c0, d4, d8, sys.current_thread);
                    break;
                case 0x2510d0:
                    sys.logf("[fs] f=%llu 2510d0 signal42 c0=%08x d4=%u d8=%u\n",
                             (unsigned long long)f, c0, d4, d8);
                    break;
                case 0x2515b0:
                    sys.logf("[fs] f=%llu 2515b0 gs-handler c0=%08x d4=%u d8=%u\n",
                             (unsigned long long)f, c0, d4, d8);
                    break;
                case 0x306758:
                case 0x3067e0:
                case 0x3067fc:
                    sys.logf("[fs] f=%llu main@%08x c0=%08x d4=%u d8=%u fl=%u\n",
                             (unsigned long long)f, pc, c0, d4, d8, fl);
                    break;
            }
        };
        long ran = 0;
        for (long s = 0; s < n && !sys.exit_requested && !sys.halt_cpu; s++) {
            sys.run_slice();
            ran = s + 1;
            if ((s % 2000) == 1999)
                std::fprintf(stderr, "  progress s=%ld frame=%llu pc=%08x thr=%u c0=%08x d4=%u d8=%u\n",
                             s + 1, (unsigned long long)sys.gs.frame_count, sys.cpu.pc,
                             sys.current_thread, sys.bus.read32(0x4aa2c0),
                             sys.bus.read32(0x4aa2d4), sys.bus.read32(0x4aa2d8));
        }
        std::fprintf(stderr, "  loop end ran=%ld n=%ld exit=%d halt=%d\n", ran, n,
                     sys.exit_requested ? 1 : 0, sys.halt_cpu ? 1 : 0);
        for (int i = 7; i + 1 < argc; i += 2) {
            u32 lo = (u32)strtoul(argv[i], nullptr, 16);
            u32 hi = (u32)strtoul(argv[i + 1], nullptr, 16);
            sys.logf("--- mem %08x..%08x ---\n", lo, hi);
            for (u32 a = lo; a < hi; a += 16)
                sys.logf("%08x: %08x %08x %08x %08x\n", a, sys.bus.read32(a), sys.bus.read32(a + 4),
                         sys.bus.read32(a + 8), sys.bus.read32(a + 12));
        }
        FILE* lf = std::fopen("tests\\fs_trace.log", "wb");
        if (lf) { std::fwrite(sys.log.data(), 1, sys.log.size(), lf); std::fclose(lf); }
        std::printf("fstrace done slices=%ld frame=%llu pc=%08x c0=%08x d4=%u d8=%u\n", n,
                    (unsigned long long)sys.gs.frame_count, sys.cpu.pc,
                    sys.bus.read32(0x4aa2c0), sys.bus.read32(0x4aa2d4), sys.bus.read32(0x4aa2d8));
        return 0;
    }
    long max_slices = argc > 2 ? atol(argv[2]) : 5000;
    const bool trace_all = argc > 3 && std::string(argv[3]) == "trace";
    if (trace_all) sys.trace_limit = 2000;
    if (argc > 3 && std::string(argv[3]) == "irqtrace") {
        int max_run = argc > 4 ? atoi(argv[4]) : 2000;  // slices before IRQ
        int max_insns = argc > 5 ? atoi(argv[5]) : 400;
        int slices = 0;
        while (!sys.in_irq && !sys.exit_requested && !sys.halt_cpu && slices < max_run) {
            sys.run_slice();
            slices++;
        }
        std::printf("--- irqtrace: slices=%d in_irq=%d saved=%u pc=%08x ---\n",
                    slices, sys.in_irq ? 1 : 0, (u32)sys.irq_frames.size(), sys.cpu.pc);
        sys.trace_limit = 0;
        for (int i = 0; i < max_insns && !sys.exit_requested && !sys.halt_cpu; i++) {
            u32 pc = sys.cpu.pc;
            u32 insn = sys.bus.read32(pc);
            std::printf("I %d pc=%08x insn=%08x ra=%08x sp=%08x v0=%08x v1=%08x a0=%08x a1=%08x a2=%08x t9=%08x irq=%d saved=%u stop=%x\n",
                        i, pc, insn, gpr32(sys.cpu, 31), gpr32(sys.cpu, 29), gpr32(sys.cpu, 2),
                        gpr32(sys.cpu, 3), gpr32(sys.cpu, 4), gpr32(sys.cpu, 5), gpr32(sys.cpu, 6),
                        gpr32(sys.cpu, 25), sys.in_irq ? 1 : 0, (u32)sys.irq_frames.size(), sys.cpu.stop);
            ee_step(sys.cpu);
            if (sys.exit_requested || sys.halt_cpu) break;
            if (sys.cpu.stop) {
                sys.handle_stop();
                if (!sys.in_irq) { std::printf("--- left IRQ at step %d pc=%08x ---\n", i, sys.cpu.pc); break; }
            }
        }
        std::printf("irqtrace end: in_irq=%d saved=%u pc=%08x ra=%08x sp=%08x\n",
                    sys.in_irq ? 1 : 0, (u32)sys.irq_frames.size(), sys.cpu.pc, gpr32(sys.cpu, 31), gpr32(sys.cpu, 29));
        return 0;
    }
    if (argc > 3 && std::string(argv[3]) == "step") {
        // Trace mode: run to the point of interest, then sample PCs with a tiny slice.
        for (int i = 0; i < 40; i++) sys.run_slice();
        std::printf("--- trace at frame=%llu pc=%08x sp=%08x ra=%08x ---\n",
                    (unsigned long long)sys.gs.frame_count, sys.cpu.pc, gpr32(sys.cpu, 29), gpr32(sys.cpu, 31));
        for (int s = 0; s < 200; s++) {
            sys.slice_budget = 128;
            u32 pc0 = sys.cpu.pc;
            sys.run_slice();
            std::printf("t=%d pc0=%08x -> pc=%08x insn=%08x r2=%08x r3=%08x r4=%08x r5=%08x r6=%08x r7=%08x\n",
                        s, pc0, sys.cpu.pc, sys.bus.read32(pc0),
                        gpr32(sys.cpu, 2), gpr32(sys.cpu, 3), gpr32(sys.cpu, 4), gpr32(sys.cpu, 5),
                        gpr32(sys.cpu, 6), gpr32(sys.cpu, 7));
        }
        u32 pc = sys.cpu.pc;
        std::printf("--- mem around %08x ---\n", pc);
        for (int i = -32; i < 64; i++) std::printf("%08x: %08x\n", pc + i * 4, sys.bus.read32(pc + i * 4));
        return 0;
    }
    u64 last_frame = 0;
    parse_pad_script();
    for (long s = 0; s < max_slices && !sys.exit_requested && !sys.halt_cpu; s++) {
        apply_pad_script(sys);
        sys.run_slice();
        if ((s % 500) == 0 || sys.gs.frame_count != last_frame) {
            if (sys.gs.frame_count != last_frame || (s % 2000) == 0) {
                std::printf("slice=%ld frame=%llu pc=%08x insn=%08x ra=%08x v0=%08x stop=%x idle=%d irq=%d saved=%u thr=%u i_stat=%08x i_mask=%08x d_stat=%08x dma=%llu prims=%llu insns=%llu\n",
                    s, (unsigned long long)sys.gs.frame_count, sys.cpu.pc, sys.bus.read32(sys.cpu.pc),
                    gpr32(sys.cpu, 31), gpr32(sys.cpu, 2),
                    sys.cpu.stop, sys.idle ? 1 : 0, sys.in_irq ? 1 : 0, (u32)sys.irq_frames.size(), sys.current_thread, sys.i_stat, sys.i_mask, sys.d_stat,
                    (unsigned long long)sys.dma_transfers, (unsigned long long)sys.gs_prims,
                    (unsigned long long)sys.insns_run);
                std::fflush(stdout);
            }
            last_frame = sys.gs.frame_count;
        }
    }
    if (FILE* lf = std::fopen("tests\\diag_full.log", "wb")) {
        std::fwrite(sys.log.data(), 1, sys.log.size(), lf);
        std::fclose(lf);
    }
    sys.gs_present();
    {
        size_t nz = 0, colored = 0;
        for (u32 px : sys.gs.out) {
            if (px) nz++;
            if ((px & 0xFF) || ((px >> 8) & 0xFF)) colored++;
        }
        auto vnz_range = [&](u32 byte_lo, u32 byte_hi) {
            size_t c = 0;
            for (u32 a = byte_lo; a + 4 <= byte_hi && a + 4 <= sizeof(sys.vram); a += 4)
                if (*(const u32*)((const u8*)sys.vram + a)) c++;
            return c;
        };
        size_t vnz = vnz_range(0, sizeof(sys.vram));
        std::printf("vram64k:");
        for (u32 b = 0; b < sizeof(sys.vram); b += 0x10000)
            std::printf(" %zu", vnz_range(b, b + 0x10000));
        std::printf("\n");
        u32 fb_draw = (u32)(sys.gs.frame[0] & 0x1FFu) << 13;
        std::printf("shot: %dx%d nonzero=%zu colored=%zu first=%08x last=%08x vram_nz_words=%zu fb0_nz=%zu fb140_nz=%zu draw_fb=%08x has_drawn=%d prim_count=%d vtx=%d\n",
                    sys.gs.out_w, sys.gs.out_h, nz, colored,
                    sys.gs.out.empty() ? 0 : sys.gs.out.front(),
                    sys.gs.out.empty() ? 0 : sys.gs.out.back(), vnz,
                    vnz_range(0, 0x118000), vnz_range(0x118000, 0x230000),
                    fb_draw, sys.gs.has_drawn ? 1 : 0, sys.gs.prim_count, sys.gs.vtx_count);
        std::printf("gs: disp1=%016llx fb1=%016llx disp2=%016llx fb2=%016llx frame0=%016llx frame1=%016llx prim=%016llx xyoff0=%016llx scissor0=%016llx test0=%016llx alpha0=%016llx tex0_0=%016llx\n",
                    (unsigned long long)sys.gs.display1, (unsigned long long)sys.gs.dispfb1,
                    (unsigned long long)sys.gs.display2, (unsigned long long)sys.gs.dispfb2,
                    (unsigned long long)sys.gs.frame[0], (unsigned long long)sys.gs.frame[1],
                    (unsigned long long)sys.gs.prim, (unsigned long long)sys.gs.xyoffset[0],
                    (unsigned long long)sys.gs.scissor[0], (unsigned long long)sys.gs.test[0],
                    (unsigned long long)sys.gs.alpha[0], (unsigned long long)sys.gs.tex0[0]);
        if (!sys.gs.out.empty()) {
            if (FILE* pf = std::fopen("tests\\shot.ppm", "wb")) {
                std::fprintf(pf, "P6\n%d %d\n255\n", sys.gs.out_w, sys.gs.out_h);
                for (u32 px : sys.gs.out) {
                    u8 rgb[3] = {(u8)(px >> 16), (u8)(px >> 8), (u8)px};
                    std::fwrite(rgb, 1, 3, pf);
                }
                std::fclose(pf);
            }
        }
    }
    if (sys.exit_requested || sys.halt_cpu) std::printf("END exit=%d halt=%d code=%d\n", sys.exit_requested, sys.halt_cpu, sys.exit_code);
    std::printf("syscalls:");
    for (int i = 0; i < 256; i++) if (sys.syscall_counts[i]) std::printf(" %02x=%llu", i, (unsigned long long)sys.syscall_counts[i]);
    std::printf("\n");
    sys.dump_threads();
    if (trace_all) {
        std::printf("table_ptr=%08x\n", sys.bus.read32(0x4e7688));
        std::printf("sif: mscom=%08x smcom=%08x msflag=%08x smflag=%08x ctrl=%08x sysreg0=%08x sysreg1=%08x sysreg2=%08x\n",
                    sys.sif.mscom, sys.sif.smcom, sys.sif.msflag, sys.sif.smflag, sys.sif.ctrl,
                    sys.sif.sysreg[0], sys.sif.sysreg[1], sys.sif.sysreg[2]);
        std::printf("--- runtime mem 01fffbc0 ---\n");
        for (u32 a = 0x1fffbc0; a < 0x1fffbe0; a += 4) std::printf("%08x: %08x\n", a, sys.bus.read32(a));
        std::printf("--- runtime mem 00589540 ---\n");
        for (u32 a = 0x589540; a < 0x5897a0; a += 4) std::printf("%08x: %08x\n", a, sys.bus.read32(a));
        std::printf("log:\n%s\n", sys.log.c_str());
    } else {
        std::printf("log tail:\n%s\n", sys.log.size() > 4000 ? sys.log.substr(sys.log.size() - 4000).c_str() : sys.log.c_str());
    }
    return 0;
}
