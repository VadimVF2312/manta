// Pure mapping tests for the PC gamepad layer (no controller required).
#include "../pc/gamepad.h"

#include <cstdio>

static int failures = 0;

static void check(bool ok, const char* what) {
    if (!ok) {
        failures++;
        std::printf("FAIL: %s\n", what);
    }
}

int main() {
    // XInput face buttons: A=Cross, B=Circle, X=Square, Y=Triangle.
    check(map_xinput_state(0x1000, 0, 0, 0, 0, 0, 0).buttons == 0x4000, "A -> Cross");
    check(map_xinput_state(0x2000, 0, 0, 0, 0, 0, 0).buttons == 0x2000, "B -> Circle");
    check(map_xinput_state(0x4000, 0, 0, 0, 0, 0, 0).buttons == 0x8000, "X -> Square");
    check(map_xinput_state(0x8000, 0, 0, 0, 0, 0, 0).buttons == 0x1000, "Y -> Triangle");

    // Shoulders, triggers, D-pad and start/select/thumb clicks.
    check(map_xinput_state(0x0100, 0, 0, 0, 0, 0, 0).buttons == 0x0400, "LB -> L1");
    check(map_xinput_state(0x0200, 0, 0, 0, 0, 0, 0).buttons == 0x0800, "RB -> R1");
    check(map_xinput_state(0, 255, 0, 0, 0, 0, 0).buttons == 0x0100, "LT -> L2");
    check(map_xinput_state(0, 0, 255, 0, 0, 0, 0).buttons == 0x0200, "RT -> R2");
    check(map_xinput_state(0, 20, 20, 0, 0, 0, 0).buttons == 0, "trigger dead zone");
    check(map_xinput_state(0x0010, 0, 0, 0, 0, 0, 0).buttons == 0x0008, "Start");
    check(map_xinput_state(0x0020, 0, 0, 0, 0, 0, 0).buttons == 0x0001, "Back -> Select");
    check(map_xinput_state(0x0040, 0, 0, 0, 0, 0, 0).buttons == 0x0002, "L3");
    check(map_xinput_state(0x0080, 0, 0, 0, 0, 0, 0).buttons == 0x0004, "R3");
    check(map_xinput_state(0x0001 | 0x0002 | 0x0004 | 0x0008, 0, 0, 0, 0, 0, 0).buttons ==
              (0x0010 | 0x0040 | 0x0080 | 0x0020),
          "D-pad");

    // Sticks: XInput +Y is up, guest +Y is down.
    GamepadState c = map_xinput_state(0, 0, 0, 0, 0, 0, 0);
    check(c.lx == 0x80 && c.ly == 0x80 && c.rx == 0x80 && c.ry == 0x80, "centered sticks");
    check(map_xinput_state(0, 0, 0, 32767, 0, 0, 0).lx > 250, "left stick right");
    check(map_xinput_state(0, 0, 0, -32768, 0, 0, 0).lx < 5, "left stick left");
    check(map_xinput_state(0, 0, 0, 0, 32767, 0, 0).ly < 5, "left stick up");
    check(map_xinput_state(0, 0, 0, 0, -32768, 0, 0).ly > 250, "left stick down");
    check(map_xinput_state(0, 0, 0, 0, 0, 32767, 0).rx > 250, "right stick right");
    check(map_xinput_state(0, 0, 0, 0, 0, 0, -32768).ry > 250, "right stick down");
    check(map_xinput_state(0, 0, 0, 1000, -1000, 0, 0).lx == 0x80, "stick dead zone");

    if (failures == 0) std::printf("gamepad_test: all checks passed\n");
    return failures ? 1 : 0;
}
