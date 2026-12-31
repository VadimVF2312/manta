// Settings file and picture scaling tests (no machine involved).
// Build: cl /std:c++17 /EHsc /I src tests\frontend_test.cpp
#include "../src/frontend.h"
#include "../src/pfs_pack.h"

#include <cstdio>
#include <cstring>

using namespace frontend;

static int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)

static bool rect(const Rect& r, int x, int y, int w, int h) { return r.x == x && r.y == y && r.w == w && r.h == h; }

int main(int argc, char** argv) {
    const std::string path = argc > 1 ? argv[1] : "frontend_test.ini";

    // Round trip.
    Settings a;
    a.width = 1920; a.height = 1080; a.aspect = kAspect16x9; a.filter = kFilterNearest; a.layout = kLayoutLetters;
    a.renderer = kRendererSoftware;
    a.fullscreen = a.show_fps = true; a.frame_limit = false;
    a.bind(14, 'P');
    CHECK(a.save(path));
    Settings b;
    CHECK(b.load(path));
    CHECK(b.width == 1920 && b.height == 1080 && b.aspect == kAspect16x9 && b.filter == kFilterNearest);
    CHECK(b.layout == kLayoutLetters && b.renderer == kRendererSoftware && b.fullscreen && b.show_fps && !b.frame_limit);
    CHECK(std::equal(a.keys, a.keys + kInputCount, b.keys));

    // Damaged values keep the defaults.
    { std::ofstream f(path); f << "width=9\nheight=abc\naspect=7\nfilter=-1\nrenderer=7\nkey_cross=999\nnonsense\n=\nshow_fps=1\r\n"; }
    Settings c, d;
    CHECK(c.load(path));
    CHECK(c.width == d.width && c.height == d.height && c.aspect == d.aspect && c.filter == d.filter);
    CHECK(c.renderer == d.renderer && c.renderer == kRendererOpenGL);
    CHECK(c.keys[14] == d.keys[14] && c.show_fps);
    CHECK(c.layout == kLayoutLetters);
    // Old config files saved the positional default without a version marker; migrate once.
    { std::ofstream f(path); f << "# Manta settings\nlayout=0\n"; }
    Settings old_cfg;
    CHECK(old_cfg.load(path) && old_cfg.layout == kLayoutLetters);
    // Once saved by this version, an explicit positional choice is preserved.
    old_cfg.layout = kLayoutPosition;
    CHECK(old_cfg.save(path));
    Settings pos_cfg;
    CHECK(pos_cfg.load(path) && pos_cfg.layout == kLayoutPosition);
    CHECK(!d.load(path + ".missing"));
    std::remove(path.c_str());

    // Binding a key that is in use swaps the two inputs.
    Settings e;
    const int cross = e.keys[14], circle = e.keys[13];
    e.bind(14, circle);
    CHECK(e.keys[14] == circle && e.keys[13] == cross);

    CHECK(rect(fit_picture(1920, 1080, kAspect4x3), 240, 0, 1440, 1080));
    CHECK(rect(fit_picture(1920, 1080, kAspect16x9), 0, 0, 1920, 1080));
    CHECK(rect(fit_picture(1280, 960, kAspect16x9), 0, 120, 1280, 720));
    CHECK(rect(fit_picture(800, 300, kAspectStretch), 0, 0, 800, 300));

    // Scaling: identity, nearest, a flat picture, channel order and the area outside the rectangle.
    const u32 src[4] = {0x112233, 0x445566, 0x778899, 0xAABBCC};
    Scaler s;
    std::vector<u32> out(16, 0xDEAD);
    s.run(src, 2, 2, out.data(), 4, 2, 2, kFilterLinear, false);
    CHECK(out[0] == src[0] && out[1] == src[1] && out[4] == src[2] && out[5] == src[3] && out[2] == 0xDEAD);
    s.run(src, 2, 2, out.data(), 4, 4, 4, kFilterNearest, false);
    CHECK(out[0] == src[0] && out[1] == src[0] && out[2] == src[1] && out[15] == src[3] && out[12] == src[2]);
    s.run(src, 2, 2, out.data(), 4, 4, 4, kFilterLinear, false);
    CHECK(out[0] == src[0] && out[15] == src[3]);
    CHECK((out[1] & 0xFF) > 0x33 && (out[1] & 0xFF) < (out[2] & 0xFF) && (out[2] & 0xFF) < 0x66);
    CHECK((out[4] & 0xFF) > 0x33 && (out[4] & 0xFF) < (out[8] & 0xFF));
    s.run(src, 2, 2, out.data(), 4, 4, 4, kFilterLinear, true);
    CHECK(out[0] == 0xFF332211u);
    bool opaque = true;
    for (u32 p : out) opaque &= (p >> 24) == 0xFF;
    CHECK(opaque);
    const std::vector<u32> flat(640 * 448, 0xFFFFFF);
    std::vector<u32> big(1920 * 1080);
    s.run(flat.data(), 640, 448, big.data(), 1920, 1920, 1080, kFilterLinear, false);
    CHECK(std::all_of(big.begin(), big.end(), [](u32 p) { return p == 0xFFFFFF; }));
    s.run(flat.data(), 640, 448, big.data(), 1920, 320, 200, kFilterLinear, false);  // shrinking
    CHECK(big[0] == 0xFFFFFF);

    // IOP pack index: front-coded names and an extension token.
    std::vector<u8> pk;
    auto put = [&](const void* p, size_t n) { pk.insert(pk.end(), (const u8*)p, (const u8*)p + n); };
    put("SceeWhPk[1/2/04,3:04:05]", 25);
    const u8 counts[8] = {25, 0, 0, 0, 2, 0, 0, 0};
    put(counts, 8);
    put("C:\\x", 5);
    const size_t tables = pk.size();
    pk.resize(tables + 0x164);
    std::memcpy(&pk[tables + 0xdc + 4], "vag", 3);
    const u8 rec1[] = {1, 0, 0, 0, 7, 0, 0, 0x10, 0x27, 0, 0, 'C', 'u', 't', '\\', '1', '0', 1};
    const u8 rec2[] = {6, 0, 0, 4, 3, 0, 0, 0x50, 0x0c, 0x21, 0, '2', '0', 1};
    put(rec1, sizeof(rec1));
    put(rec2, sizeof(rec2));
    const auto idx = pfs_pack_index(pk);
    CHECK(idx.size() == 2);
    CHECK(idx.size() == 2 && idx[0].name == "cut\\10.vag" && idx[0].offset == 2048 && idx[0].size == 10000);
    CHECK(idx.size() == 2 && idx[1].name == "cut\\20.vag" && idx[1].offset == 6 * 2048 && idx[1].size == 0x210c50);
    pk.resize(pk.size() - 4);  // truncated record is dropped, not read past the end
    CHECK(pfs_pack_index(pk).size() == 1);
    CHECK(pfs_pack_index({}).empty());

    std::printf(failures ? "%d check(s) failed\n" : "frontend: all checks passed\n", failures);
    return failures != 0;
}
