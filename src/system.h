// The Manta machine: EE CPU(s), memory bus, and the PS2 hardware models.
#pragma once
#include <vector>
#include <string>
#include <functional>

#include "common.h"
#include "ee/cpu.h"
#include "bus.h"

// ---------------------------------------------------------------------------------------------
// Hardware register blocks
// ---------------------------------------------------------------------------------------------

struct EeTimer {
    bool started = false;
    u32 count = 0, mode = 0, comp = 0, hold = 0;
    u64 last_count = 0;         // in bus cycles (matches System::counter)
};

struct DmacChannel {
    u32 chcr = 0, madr = 0, qwc = 0, tadr = 0, asr0 = 0, asr1 = 0, sadr = 0;
    u32 tag_id = 0;
};

struct Vif {
    // Registers (see ps2tek; each register occupies 16 bytes in the I/O window)
    u32 stat = 0, err = 0, mark = 0, cycle = 0x0101, mode = 0, num = 0, mask = 0, code = 0, itops = 0;
    u32 base = 0, ofst = 0, tops = 0, itop = 0, top = 0, mskpath3 = 0;
    u32 row[4]{}, col[4]{};
    // Word-stream decoder state
    enum State : u32 { ST_CMD = 0, ST_UNPACK = 1, ST_MPG = 2, ST_DIRECT = 3, ST_ROW = 4, ST_COL = 5, ST_STMASK = 6 };
    u32 state = ST_CMD;
    u32 cmd = 0;                // last VIFcode word
    u32 data_left = 0;          // remaining 32-bit words in the current data phase
    u32 data_pos = 0;           // words received so far
    u32 data_total = 0;         // total words in the current data phase
    u8  data_buf[4160]{};       // accumulated UNPACK input bytes (256 vectors * 16 bytes + padding)
    u32 data_have = 0;          // bytes accumulated in data_buf
    // UNPACK parameters
    u32 unpack_fmt = 0;
    u32 unpack_addr = 0;        // byte address in VU data memory
    u32 unpack_count = 0;       // number of destination vectors to write
    u32 unpack_items = 0;       // number of input items available in data_buf
    bool unpack_mask = false;
    bool unpack_uns = false;
    u32 unpack_cl = 1, unpack_wl = 1;
    // MPG / DIRECT parameters
    u32 mpg_addr = 0;
    u32 row_words[4]{};
    u32 direct_words[4]{};
    u64 direct_lo = 0;
    // 32-bit FIFO write assembly (two words fill a 64-bit half; only used by VIF FIFO port)
    u32 fifo_words[2]{};
    u32 fifo_n = 0;
};

struct Gif {
    u32 ctrl = 0, mode = 0, stat = 0, tag[4]{};
    u32 cnt = 0, p3cnt = 0, p3tag = 0;
    // packet decoder
    bool in_packet = false;     // tag parsed, waiting for/processing data
    bool have_tag_lo = false;   // first qword of a GIFtag received
    bool drop_qword = false;    // discard REGLIST odd-doubleword padding
    u32 nloop = 0, nreg = 0, flg = 0, eop = 0, pre = 0, prim = 0;
    u32 loop_left = 0;
    u32 reg_list[16]{};
    int reg_pos = 0;
    u64 tag_lo = 0;
    u64 data_lo = 0;
    bool have_data_lo = false;
    u64 data_first = 0;         // assembled PACKED quadword high/low halves
    u32 fifo_words[4]{};
    u32 fifo_n = 0;
    // Diagnostic ring of the most recent GIFtags (used by the diag harness).
    struct TagTrace { u64 lo = 0, hi = 0; u32 qwords = 0; bool finished = false; };
    TagTrace trace[8]{};
    u32 trace_seq = 0;
};

struct Ipu {
    u32 ctrl = 0, cmd = 0, cmd_data = 0, th = 0;
    bool busy = false, started = false, pumping = false;
    std::vector<u8> in, out;    // input bitstream and decoded output, whole quadwords
    size_t pos = 0;             // bit position in `in`
    size_t out_pos = 0;
    u8 iq[64]{}, niq[64]{};     // quantiser matrices in raster order
    u16 vq[16]{};
    // Decoder state that a command starved of input has to roll back.
    struct State {
        int dc[3]{};
        int qscale = 0;
        u32 count = 0;          // CSC / PACK macroblocks done
        bool in_slice = false, need_mb = true;
    } st, saved;
    size_t saved_pos = 0;
    u64 commands = 0;
};

struct Gs {
    // privileged registers (0x12000000)
    u64 pmode = 0, smode1 = 0, smode2 = 0, srfsh = 0, synch1 = 0, synch2 = 0, syncv = 0;
    u64 dispfb1 = 0, display1 = 0, dispfb2 = 0, display2 = 0;
    u64 extbuf = 0, extdata = 0, extwrite = 0, bgcolor = 0;
    u64 csr = 0, imr = 0, busdir = 0, siglblid = 0;
    // Internal registers (full 64-bit storage; see ps2tek GS register list)
    u64 frame[2]{}, zbuf[2]{}, xyoffset[2]{}, tex0[2]{}, tex1[2]{}, tex2[2]{}, clamp[2]{};
    u64 alpha[2]{}, scissor[2]{}, test[2]{}, fba[2]{}, miptbp1[2]{}, miptbp2[2]{};
    u64 texclut = 0, fogcol = 0, texa = 0, fog = 0, dthe = 0, colclamp = 0, pabe = 0, dimx = 0, scanmsk = 0;
    u64 prmodecont = 0, prmode = 0, texflush = 0;
    u64 prim = 0, rgbaq = 0, st = 0, uv = 0, xyzf2 = 0, xyzf3 = 0, xyz2 = 0, xyz3 = 0;
    u64 bitbltbuf = 0, trxpos = 0, trxreg = 0, trxdir = 0, hwreg = 0;
    // Vertex assembly
    struct Vertex {
        s32 x = 0, y = 0;   // pixel coordinates (after XYOFFSET subtraction, 12.4 fixed point)
        u32 z = 0;          // Z (24 or 32 bit)
        u32 color = 0;      // RGBA8 (R bits 0-7, G 8-15, B 16-23, A 24-31)
        u32 r = 0, g = 0, b = 0, a = 0;
        u32 u = 0, v = 0;   // texcoords (14-bit fixed point, 10.4)
        f32 s = 0, t = 0, q = 1.0f;
        u32 fog = 0;
        bool z32 = false;   // true when the vertex came from XYZ2/XYZ3
    };
    Vertex vtx[3]{};
    int vtx_count = 0;
    int prim_count = 0;
    // VRAM and output
    u8* vram = nullptr;         // 4 MB in the native page/block layout
    std::vector<u32> out;       // presentation buffer, packed 0x00RRGGBB per pixel
    int out_w = 0, out_h = 0;
    bool frame_dirty = true;
    u64 frame_count = 0;
    u32 draw_fb = 0;            // last FRAME register value used for drawing
    bool has_drawn = false;
    // GIF -> VRAM transfer cursor
    bool trx_active = false;
    u32 trx_px = 0, trx_py = 0, trx_w = 0, trx_h = 0, trx_dx = 0, trx_dy = 0;
    u64 trx_acc = 0;            // partially received pixel bits
    u32 trx_bits = 0;
    // On-chip palette buffer: 32-bit entries keep their upper halves at +256.
    u16 clut[512]{};
    u32 clut_cbp[2]{};
};

struct Sif {
    u32 mscom = 0, smcom = 0, msflag = 0, smflag = 0, ctrl = 0;
    // Software registers (SIF_SYSREG_* = 0x80000000 | index), maintained by the EE kernel.
    u32 sysreg[32]{};
    // EE-side SIF command receive buffer, learned from SIF_CMD_INIT_CMD.
    u32 ee_pktbuf = 0;
    // Extra data block that preceded the current EE->IOP command packet (RPC call payload).
    u32 extra_dst = 0, extra_size = 0;
    std::vector<u8> extra;
    // Synthetic IOP RPC servers handed out by SIF_CMD_RPC_BIND.
    struct RpcServer { u32 sid = 0, sd = 0, buf = 0, cbuf = 0; };
    std::vector<RpcServer> rpc_servers;
    // Packets waiting to be delivered from the synthetic IOP to the EE command buffer.
    std::vector<std::vector<u32>> tx_queue;
    // Synthetic PFS client (IOP side) talking to the game's EE-side RPC server SID 0x791.
    // state: 0=idle, 1=waiting to retry bind, 2=bind sent, 3=bound.
    int pfs_state = 0;
    int pfs_retry = 0;
    u32 pfs_cd = 0x0001595cu;   // mirrors PFS.IRX's SifRpcClientData_t address
    u32 pfs_pkt = 0x00070000u;
    u32 pfs_rpc_id = 1;
    u32 pfs_sd = 0, pfs_buf = 0, pfs_cbuf = 0;
    // Deferred completion of synthetic PFS rpc 0 reads. The guest submits the request
    // and then marks the slot busy (-2); completing synchronously inside the send syscall
    // would let that store overwrite the completion status, so completion is applied a
    // couple of slices later once the guest has finished the submit path.
    struct PendingPfsRead {
        u32 ctrl = 0;
        u32 progress = 0;
        u32 status = 0;      // 0 on success, negative error code otherwise
        u32 ee_rpc = 0;      // EE-side SID 0x791 RPC number to invoke on completion
        int delay = 2;
        u32 wait = 0;
        std::vector<u8> tail;
    };
    std::vector<PendingPfsRead> pfs_pending;
    // EE pack file selected by the game through PFS rpc 4 (e.g. "\PACK_EE.PAK;1"). Requests
    // whose path is not a disc file ("bigfiles\...") are slices of this pack, addressed in
    // 2048-byte blocks by the request's start-block field.
    std::string pfs_pack_path;
    // PCM ring of the movie player: an SPU2 block transfer that loops over IOP memory.
    struct SdBlock { u32 base = 0, size = 0, start = 0; bool playing = false; u64 since = 0; } sd_block;
    // SOUNDSYS.IRX mirrors its voice/channel/slot tables into the game after every command
    // packet: 48 voices * 0x14, 19 channels * 0x6c, 4 SPU slots * 0x28, tick and free memory.
    // IOP packs opened through PFS rpc 3 (cutscene audio, banks, dialogue, music).
    std::vector<std::string> iop_packs;
    u32 snd_banks = 0;  // sound bank handles given out so far
    struct SoundSys {
        static constexpr u32 kTableSize = 0x1140;
        static constexpr u32 kChannels = 0x3c0, kSlots = 0xbc4;
        std::vector<u8> table;
        // Client of the game's status server, SID 0x1231. Same states as pfs_state.
        int state = 0, retry = 0;
        u32 sd = 0, buf = 0;
        bool send_table = false;
        // Cutscene stream (always channel 0).
        u32 stream_bytes = 0;
        int load_wait = 0;      // vblanks until the current disc/SPU transfer completes
        bool playing = false;
        u64 play_vblanks = 0, play_length = 0;
    } snd;
    // Synthetic XMCSERV/XMCMAN memory card state. The card is present and formatted so
    // games do not stop at the "insert a memory card" dialog.
    bool mc_present = true;
    bool mc_formatted = true;
    u32 mc_free_clusters = 8000;
    // An IOP reset command was received; the synthetic IOP finishes booting on the next
    // SMFLAG poll (the EE polls SMFLAG BOOTEND via SifIopSync right after SifIopReset).
    bool iop_reset_pending = false;
    // Four-character IOP kernel version returned by LOADFILE/FILEIO RPC 0xFF.
    // A real PS2 BIOS ROM starts as "...." until the game reboots the IOP with
    // an IOPRPxxx.IMG image (which updates this to e.g. "2800", "2420", "3000").
    char iop_version[5] = {'.', '.', '.', '.', 0};
    // Synthetic module IDs handed out by LOADFILE module-load RPCs (real IOP IDs are > 0).
    u32 next_module_id = 1;
    // Synthetic IOP heap handed out by the system service SID 0x80000003 (rpc 1 alloc /
    // rpc 2 free). The addresses are opaque to the EE and only passed back to IOP RPCs,
    // so a bump allocator above the fixed synthetic IOP buffers is sufficient.
    u32 iop_heap_next = 0x00300000u;
    // Extended FILEIO (SID 0x80000001) async client used by some games. RPC 0xFF sends
    // the EE address of a completion block (the version handshake still returns the IOP
    // version in the RPC reply). Operations reply non-zero and later complete through a
    // SIF command (CID 0x80000011) after the completion block has been filled in EE RAM.
    u32 fileio_completion = 0;
    struct FileIoFd {
        bool used = false;
        std::string path;
        u64 pos = 0;
        u64 size = 0;
        u32 flags = 0;
        // When the path is not on the disc itself but inside the currently loaded DI
        // archive (.IMG), reads are served from that archive at image_base + pos.
        bool in_image = false;
        u64 image_base = 0;
    };
    std::vector<FileIoFd> fileio_fds;
    struct PendingFileIo {
        u32 block_addr = 0;
        u32 data_dest = 0;
        std::vector<u8> data;
        std::vector<u8> block;
        int delay = 2;
    };
    std::vector<PendingFileIo> fileio_pending;
    static constexpr u32 kIopRamSize = 4u * 1024u * 1024u;
    static constexpr u32 kIopRamMask = kIopRamSize - 1u;
    std::vector<u8> iop_ram;  // 4 MB IOP RAM mirror for SIF DMA -> SPU2/AutoDMA/HLE drivers

    // Synthetic DARE_RE.IRX (SID 0x12345678): Ubisoft's combined DI archive loader and
    // sound RPC server. The DI archive index is parsed from the .IMG through the host
    // file loaders; read requests copy archive ranges straight into EE RAM or SPU2 RAM.
    struct DareEntry {
        std::string path;       // normalized: uppercase, '\' separators, no leading '\'
        u32 flag = 0, type = 0;
        u32 zipped = 0, unzipped = 0;
        u64 offset = 0;
        u32 handle = 0;         // 0x400 + entry index
    };
    // DARE_RE.IRX movie audio player (ssMov* + SPU2 streaming).
    struct DareMov {
        bool initialized = false;
        u32 size = 0, ring[2] = {}, spu_size = 0, chunk = 0, spu[2] = {};
        s16 voice[2] = {0, 0};
        s32 volume = 0;
        u32 spu_off = 0, ring_off = 0;
        s32 irq_off = -1, end = -1;
        u32 total_sent = 0;
        u16 state = 0;          // 0=stopped, 1=playing, 2=stopping
        u64 kicks = 0, irqs = 0;
    };
    // Active DARE_RE.IRX SFX/stream voice (allocated on SPU2 via audio::sd_*).
    struct DareVoice {
        bool used = false;
        bool report_pos = false;
        bool paused = false;
        u32 ee_id = 0;
        u32 flags = 0;
        u32 base_pitch = 0x10000u;
        u32 channels = 1;
        u32 sample_count = 0;
        u32 spu_size = 0;
        u32 spu_addr = 0;
        u16 last_pitch = 0x1000u;
        int core = 0;
        int hw_voice[2] = {-1, -1};
    };
    struct DareState {
        bool loaded = false;
        std::string image_path; // normalized disc path used with the file loaders
        u32 image_handle = 0;
        std::vector<DareEntry> entries;
        u32 next_req = 1;
        u32 verbose = 0;
        u32 poll_logs = 0;
        u32 cancel_logs = 0;
        u32 misc_logs = 0;
        DareMov mov;
        DareVoice voices[24];
        u32 invalid_ids[24]{};
        u32 invalid_count = 0;
        bool invalid_reset = false;
    } dare;
};

// Synthetic PADMAN/XPADMAN state. Each opened port/slot owns a 256-byte double buffer in
// EE RAM that we refresh once per vblank, mirroring the DMA updates of real padman.
struct PadSlot {
    u32 area = 0;       // EE address of struct pad_data_new[2] (0 = closed)
    u32 frame = 0;      // next frame number written to the buffer
    // Controller id reported to the game. A real pad powers up digital; the game then asks for
    // analog mode and, on a DualShock 2, for the pressure-sensitive report.
    u8 mode = 0x41;     // 0x41 digital, 0x73 analog, 0x79 analog + pressure
};
struct GuestPadState {  // not "PadState": libnx owns that name
    PadSlot slots[2][4];
    u16 buttons = 0;    // active-high pressed buttons using the PAD_* bit layout
    u8 rx = 0x80, ry = 0x80, lx = 0x80, ly = 0x80;
    u32 modver = 0x0306;
    // Optional auto-skip of video playback: tap Start while the IPU is decoding.
    bool skip_movies = false;
    u64 movie_last_cmds = 0, movie_until = 0, movie_next_tap = 0, movie_hold_until = 0;
    u16 movie_buttons = 0;
};

// EE kernel thread status values (guest-visible THS_* values)
enum : u32 {
    kThRun = 1, kThReady = 2, kThWait = 4, kThSuspend = 8, kThWaitSuspend = 0x0C, kThDormant = 0x10,
};

struct GuestThread {
    EeCpu ctx;
    u32 id = 0;
    u32 status = 0;
    u32 priority = 0;
    u32 init_priority = 0;
    u32 wakeup_count = 0;
    u32 wait_type = 0;
    u32 wait_id = 0;
    u32 wait_arg = 0;
    u32 entry = 0;
    u32 stack = 0, stack_size = 0;
    u32 gp = 0;
    u32 attr = 0;
    u32 wakeup_reason = 0;
    u64 last_run = 0;
    bool used = false;
};

struct Sema {
    u32 id = 0, count = 0, max_count = 0, init_count = 0, attr = 0;
    std::vector<u32> waiters;
    bool used = false;
};

struct IntcHandler {
    u32 id = 0;
    u32 cause = 0;
    u32 fn = 0;
    u32 arg = 0;
    u32 gp = 0;             // GP captured when the handler was registered
    u32 flag = 0;
    bool used = false;
    bool dmac = false;
    bool enabled = true;
};

// One active interrupt dispatch. `saved` is the interrupted context, restored once
// the handler chain for this cause returns. `last_handler_id` anchors the next chain link.
struct IrqFrame {
    EeCpu saved;
    bool dmac = false;
    u32 cause = 0;
    u32 last_handler_id = 0;
};

// Kernel options (Config / OSD config)
struct KernelConfig {
    u32 osd_config[16]{};
    u32 osd_config2[2]{};
    u32 mem_mode = 0;
    u32 gs_h = 0, gs_v = 0;
    u32 language = 0;
};

// ---------------------------------------------------------------------------------------------
// System
// ---------------------------------------------------------------------------------------------
struct System {
    Bus bus;
    EeCpu cpu;
    alignas(64) u32 vram[kGsVramSize / 4];
    u8 vu0_code[kVu0CodeSize]{}, vu0_data[kVu0DataSize]{};
    u8 vu1_code[kVu1CodeSize]{}, vu1_data[kVu1DataSize]{};

    // Timers & INTC
    EeTimer timers[4];
    u32 i_stat = 0, i_mask = 0;
    u64 counter = 0;            // free-running 64-bit cycle counter

    // DMAC
    DmacChannel dmac[10];
    u32 d_ctrl = 0, d_stat = 0, d_pcr = 0, d_sqwc = 0, d_rbsr = 0, d_rbor = 0, d_stadr = 0;
    u32 d_enable_w = 0;

    // VIF / GIF / GS / SIF
    Vif vif[2];
    Gif gif;
    Ipu ipu;
    Gs gs;
    Sif sif;
    GuestPadState pad;

    // Kernel / HLE
    KernelConfig kcfg;
    std::vector<GuestThread> threads;
    std::vector<Sema> semas;
    std::vector<IntcHandler> handlers;
    u32 vcommon_handlers[16]{};  // SetVCommonHandler (syscall 0x0E) exception table
    u32 current_thread = 1;
    u32 next_thread_id = 2, next_sema_id = 1;
    u64 run_seq = 0;
    bool kernel_hle = true;
    bool exit_requested = false;
    bool halt_cpu = false;
    int exit_code = 0;
    u32 main_pc = 0;
    u32 main_gp = 0;
    u32 heap_end = 0;
    u32 stack_alloc = 0;        // bump allocator for thread stacks (grows down)
    u32 args_addr = 0;          // argv region for _ExecPS2 / _LoadExecPS2
    // Frontend file lookup used by _LoadExecPS2 (ISO / directory).
    std::function<bool(const std::string&, std::vector<u8>&)> file_loader;
    // Optional range read (offset, size, data) for streaming file reads.
    std::function<bool(const std::string&, u64, u64, std::vector<u8>&)> file_range_loader;
    // Optional file size lookup for SEEK_END and short-read handling.
    std::function<bool(const std::string&, u64&)> file_size_loader;
    // Synthetic PS2 memory card (XMCSERV/XMCMAN HLE). The card is a small virtual
    // filesystem; persistence is delegated to the frontend through load/save callbacks.
    struct MemCardEntry {
        u32 id = 0;
        std::string path;       // normalized absolute path, e.g. "/BESLES-51234/icon.sys"
        bool is_dir = false;
        u32 attr = 0;           // sceMcFileAttr* mode bits
        u8 created[8]{}, modified[8]{};
        std::vector<u8> data;
    };
    struct MemCardHandle {
        bool used = false;
        u32 entry_id = 0;
        u32 pos = 0;
        bool readable = false, writable = false;
        bool is_dir = false;
    };
    struct MemCardState {
        bool loaded = false;
        bool formatted = true;
        std::string cwd = "/";
        u32 next_id = 1;
        std::vector<MemCardEntry> entries;
        std::vector<MemCardHandle> handles;
        // Enumeration state for GETDIR continuation calls (mode bit 0).
        bool enum_valid = false;
        std::string enum_dir, enum_pattern;
        size_t enum_pos = 0;
        std::function<bool(std::vector<u8>&)> loader;
        std::function<void(const std::vector<u8>&)> saver;
    } memcard;
    void memcard_ensure_loaded();
    void memcard_persist();
    // Interrupt dispatch state
    std::vector<IrqFrame> irq_frames;
    // User contexts suspended while a guest-installed syscall handler (SetSyscall) runs.
    std::vector<EeCpu> syscall_saved;
    u32 intc_delay = 0;          // instructions remaining before a newly raised INTC line is delivered
    u32 irq_return_addr = 0;
    u32 thread_exit_addr = 0;
    bool in_irq = false;
    bool idle = false;           // no runnable thread; waiting for an interrupt
    u32 vsync_flag_ptr = 0, vsync_csr_ptr = 0;
    u32 cpu_timer_handler = 0;
    u64 cpu_timer = 0;
    u32 sif_dma_id = 1;
    u64 next_vblank = 0;
    u64 vblank_period = 2460060;  // 147.456 MHz bus clock / 59.94 Hz
    u64 audio_cycle_acc = 0;      // fractional vblank -> 48 kHz sample accumulator
    u32 slice_budget = 0x4000;
    u32 slice_cur_budget = 0;     // active slice budget for intra-slice COP0 Count
    u32 cop0_count_bias = 0;      // offset applied by guest MTC0 $9 (Count)

    // R5900 COP0 Count ($9) runs globally at 294.912 MHz (2x bus clock), independent of thread switches.
    u32 cop0_count_read() const {
        const u32 intra = (cpu.slice_left <= slice_cur_budget) ? (slice_cur_budget - cpu.slice_left) * 4u : 0u;
        return (u32)(counter * 2ull) + intra + cop0_count_bias;
    }
    void cop0_count_write(u32 v) {
        const u32 intra = (cpu.slice_left <= slice_cur_budget) ? (slice_cur_budget - cpu.slice_left) * 4u : 0u;
        cop0_count_bias = v - ((u32)(counter * 2ull) + intra);
    }
    // Diagnostic ring of the most recent DMAtags processed (used by the diag harness).
    std::string kput_buf;
    std::string log;
    std::vector<std::string> recent_prints;
    // statistics
    u64 insns_run = 0, blocks_run = 0, dma_transfers = 0, gs_prims = 0;
    u64 syscall_counts[256]{};
    // debugging
    u32 trace_limit = 0;
    std::function<void(const char*)> log_cb;
    std::function<void(EeCpu&, u32)> pc_hook;

    System();
    ~System();
    void reset();
    void load_bios(const u8* data, u32 size);
    // Copies a guest program image and sets PC. Returns true on success.
    bool load_ram(u32 addr, const u8* data, u32 size);

    // ---- I/O ----
    u32 io_read(u32 p, int size);
    void io_write(u32 p, u32 v, int size);
    void io_write128(u32 p, u64 lo, u64 hi);
    u32 gs_priv_read(u32 p, int size);
    void gs_priv_write(u32 p, u32 v, int size);
    void logf(const char* fmt, ...);

    // ---- INTC / timers ----
    void intc_raise(u32 bit);
    bool intr_pending() const;
    void idle_tick();
    void timers_tick(u32 cycles);
    void timers_write(int n, u32 off, u32 v);
    u32 timers_read(int n, u32 off);
    void timers_update(int n, u64 now);

    // ---- DMAC ----
    u32 dmac_read(u32 off);
    void dmac_write(u32 off, u32 v);
    void dmac_run_channel(int ch);
    void dmac_finish(int ch);

    // ---- IPU ----
    u32 ipu_read(u32 off);
    void ipu_write(u32 off, u32 v);
    void ipu_pump();
    void ipu_in_append(u64 lo, u64 hi);
    void ipu_out_append(const u8* data, u32 bytes);
    bool ipu_out_pop(u64& lo, u64& hi);
    bool ipu_dma_pull(u64& lo, u64& hi);  // next quadword from DMA channel 4 (implemented in dmac.cpp)
    void ipu_dma_drain();                 // output FIFO -> DMA channel 3

    // ---- VIF ----
    void vif_push32(int idx, u32 w);
    void vif_push128(int idx, u64 lo, u64 hi);
    void vif_process(int idx);
    u32 vif_read(int idx, u32 off);
    void vif_write(int idx, u32 off, u32 v);
    void vif_reset(int idx);
    void vif_reset_regs(int idx);   // FBRST reset (keeps ROW/COL registers)

    // ---- GIF / GS ----
    void gif_push_qword(u64 q);
    void gif_tag(u64 lo, u64 hi);
    void gif_reg_write(u32 reg, u64 data);
    u32 gif_read(u32 off);
    void gif_write(u32 off, u32 v);
    void gif_reset();
    void gs_reset();
    u32 gs_read_reg(u32 idx);
    void gs_write_reg(u32 idx, u64 data);
    void gs_vertex_kick(const Gs::Vertex& v, bool skip);
    void gs_draw_triangle(const Gs::Vertex& a, const Gs::Vertex& b, const Gs::Vertex& c);
    void gs_draw_sprite(const Gs::Vertex& a, const Gs::Vertex& b);
    void gs_draw_line(const Gs::Vertex& a, const Gs::Vertex& b);
    void gs_draw_point(const Gs::Vertex& a);
    void gs_image_write(u32 x, u32 y, u32 w, u32 h, u32 psm, const u8* data, u32 words);
    void gs_image_transfer(const u8* data, u32 bytes, u32 w, u32 h);
    void gs_present();
    void gs_put_pixel(int x, int y, u32 rgba);
    void gs_put_pixel_blend(int x, int y, u32 rgba);
    // internal raster helpers (implemented in hw/gs.cpp)
    u32 gs_pixel_u32(u64 frame_reg, int x, int y);
    void gs_pixel_put(u64 frame_reg, int x, int y, u32 rgba, bool blend);
    u32 gs_texel(u64 tex0, int u, int v);
    u32 gs_blend_pixel(u32 src, u32 dst);
    bool gs_scissor_ok(int x, int y) const;
    int gs_prim_type() const;
    u32 gs_prim_attr() const;

    // ---- VU ----
    void vu_exec_micro(int unit, u32 start_pc, u32 max_cycles);
    u32 vu_mem_read32(int unit, u32 addr);
    void vu_mem_write32(int unit, u32 addr, u32 v);
    // VU data memory (used by VIF unpack and VU micro / COP2 LQC2/SQC2)
    u8* vu_data_mem(int unit) { return unit == 0 ? vu0_data : vu1_data; }
    u8* vu_code_mem(int unit) { return unit == 0 ? vu0_code : vu1_code; }
    u32 vu_mem_size(int unit, bool code) const {
        if (unit == 0) return code ? kVu0CodeSize : kVu0DataSize;
        return code ? kVu1CodeSize : kVu1DataSize;
    }

    // ---- CPU / kernel ----
    void kernel_init();
    void start_main(u32 pc, u32 gp, u32 sp, u32 a0 = 0);
    // Reset kernel state and start `entry` with ps2sdk-compatible args (ExecPS2).
    void exec_ps2(u32 entry, u32 gp, int argc, u32 argv_ptr);
    void exec_ps2_args(u32 entry, u32 gp, const std::vector<std::string>& args);
    void run_slice();
    void run_forever(u32 max_frames = 0);
    void handle_stop();
    void syscall(EeCpu& c);
    void schedule();
    void switch_to(u32 thread_id);
    GuestThread* current();
    u32 create_thread(u32 entry, u32 priority, u32 stack, u32 stack_size, u32 init_priority, u32 attr, u32 gp);
    void wake_thread(u32 id, u32 reason);
    int find_thread(u32 id);
    int alloc_sema(u32 init, u32 max, u32 attr);
    bool signal_sema(u32 id, u32 count);
    bool wait_sema(u32 id, u32 count);
    // Interrupt handlers (HLE threads are not modelled; handlers are invoked synchronously)
    void vblank();
    void check_irq(EeCpu& c);
    IntcHandler* find_irq_handler(bool dmac, u32 cause, u32 after_id, size_t& out_index);
    void enter_irq_handler(EeCpu& c, bool dmac, u32 cause, IntcHandler& h);
    // Synthetic IOP SIF command endpoint (answers the commands a game needs to boot).
    void sif_iop_receive(u32 src, u32 dst, u32 size, u32 attr);
    void sif_iop_send_packet(const u32* words, u32 word_count);
    void sif_iop_send_cmd(u32 cid, const u32* extra, u32 extra_words);
    void sif_iop_send_rend(const u32* req, u32 req_cid, u32 sd, u32 buf, u32 cbuf,
                           const u8* data, u32 data_size, u32 data_dest);
    u32  sif_iop_rpc_call(u32 sid, u32 rpc_number, const u8* send, u32 send_size,
                          std::vector<u8>& reply);
    u32  fileio_rpc_custom(u32 rpc_number, const u8* send, u32 send_size,
                           std::vector<u8>& reply);
    void fileio_process_pending();
    void sif_raise_dmac5();
    void sif_iop_pump();
    void pfs_process_pending();
    void sif_iop_queue_ee_bind(u32 sid, u32 cd);
    void sif_iop_send_ee_call(u32 cd, u32 sd, u32 buf, u32 rpc_number,
                              const std::vector<u8>& payload, u32 rmode);
    u32  sif_pad_rpc(u32 sid, u32 rpc_number, const u8* send, u32 send_size,
                     std::vector<u8>& reply);
    u32  sif_memcard_rpc(u32 rpc_number, const u8* send, u32 send_size,
                         std::vector<u8>& reply);
    // Universal Sony SDRDRV (libsd RPC, SID 0x80000701) backed by software SPU2.
    u32  sif_sdr_rpc(u32 rpc_number, const u8* send, u32 send_size, std::vector<u8>& reply);
    // DARE movie audio player & SFX stack HLE (backed by universal audio::sd_*).
    void dare_mov_init();
    void dare_mov_create(u32 size, u32 ring0, u32 ring1, u32 spu_size,
                         u32 spu0, u32 spu1, s16 voice0, s16 voice1);
    void dare_mov_destroy();
    void dare_mov_reset();
    void dare_mov_set_end(u32 end);
    void dare_mov_start(u32 pitch, u32 volume);
    void dare_mov_stop(u32 arg);
    void dare_mov_on_spu_irq(int core);
    void dare_exec_stack(const u8* send, u32 send_size);
    void dare_prepare_voices_data(std::vector<u8>& out);
    u32  sif_soundsys_rpc(u32 rpc_number, const u8* send, u32 send_size, std::vector<u8>& reply);
    u32  iop_pack_file_size(const std::string& path);
    void soundsys_reset();
    void soundsys_commands(const u8* send, u32 send_size);
    void soundsys_stop_stream();
    void soundsys_vblank();
    u32  sif_scream_rpc(u32 sid, u32 rpc_number, const u8* send, u32 send_size,
                        std::vector<u8>& reply);
    // Synthetic DARE_RE.IRX RPC server (SID 0x12345678).
    bool dare_read_range(const std::string& path, u64 offset, u64 size, std::vector<u8>& out);
    bool dare_load_image(const std::string& raw_path);
    u32  sif_dare_rpc(u32 rpc_number, const u8* send, u32 send_size, std::vector<u8>& reply);
    void pad_update_slot(int port, int slot);
    void pad_update_all();

    // debug
    void dump_threads();
};

extern "C" {
// Platform hooks implemented by each frontend:
//   Allocate a JIT buffer with separate RW and RX views. Returns false on failure.
bool manta_jit_alloc(u32 size, u8** rw, u8** rx);
void manta_jit_publish(u32 offset, u32 size);  // make code visible/executable
// Toggle the JIT buffer between writable and executable mapping (no-op when unified).
void manta_jit_writable(bool writable);
}
