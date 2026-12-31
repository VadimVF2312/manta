// PC gamepad support: XInput (Xbox controllers) and DirectInput (other USB/Bluetooth pads).
#pragma once

#include "../src/common.h"

#include <memory>
#include <string>

struct GamepadImpl;

struct GamepadState {
    u16 buttons = 0;  // guest PAD bits: Select, L3, R3, Start, Up, Right, Down, Left, L2, R2, L1, R1, Triangle, Circle, Cross, Square
    u8 lx = 0x80, ly = 0x80, rx = 0x80, ry = 0x80;  // 0..255, 0x80 centered; Y grows downward
};

// Maps a signed stick axis (-32768..32767) to the guest's 0..255 range with a dead zone.
inline u8 pad_axis_from_signed(s32 v, s32 deadzone = 2000) {
    if (v > -deadzone && v < deadzone) v = 0;
    s32 out = (v + 32768) >> 8;
    if (out < 0) out = 0;
    if (out > 255) out = 255;
    return (u8)out;
}

// Pure XInput mapping helper (exposed for tests).
// Bits follow XINPUT_GAMEPAD_*; triggers are 0..255.
inline GamepadState map_xinput_state(u16 buttons, u8 left_trigger, u8 right_trigger,
                                     s16 lx, s16 ly, s16 rx, s16 ry) {
    GamepadState s;
    auto bit = [&](u16 host, u16 guest) {
        if (buttons & host) s.buttons |= guest;
    };
    bit(0x0001, 0x0010);  // D-pad up
    bit(0x0002, 0x0040);  // D-pad down
    bit(0x0004, 0x0080);  // D-pad left
    bit(0x0008, 0x0020);  // D-pad right
    bit(0x0010, 0x0008);  // Start
    bit(0x0020, 0x0001);  // Back -> Select
    bit(0x0040, 0x0002);  // Left thumb -> L3
    bit(0x0080, 0x0004);  // Right thumb -> R3
    bit(0x0100, 0x0400);  // LB -> L1
    bit(0x0200, 0x0800);  // RB -> R1
    bit(0x1000, 0x4000);  // A -> Cross
    bit(0x2000, 0x2000);  // B -> Circle
    bit(0x4000, 0x8000);  // X -> Square
    bit(0x8000, 0x1000);  // Y -> Triangle
    if (left_trigger >= 30) s.buttons |= 0x0100;   // LT -> L2
    if (right_trigger >= 30) s.buttons |= 0x0200;  // RT -> R2
    // XInput +Y is up, the guest pad expects +Y down.
    s.lx = pad_axis_from_signed(lx);
    s.ly = pad_axis_from_signed(-(s32)ly);
    s.rx = pad_axis_from_signed(rx);
    s.ry = pad_axis_from_signed(-(s32)ry);
    return s;
}

class Gamepad {
public:
    Gamepad();
    ~Gamepad();
    Gamepad(const Gamepad&) = delete;
    Gamepad& operator=(const Gamepad&) = delete;

    // Polls the first connected gamepad at up to 250 Hz. When the game window is not
    // active (or a key is being rebound), the resulting state is neutral.
    void poll(void* native_window, bool window_active);

    const GamepadState& state() const { return state_; }
    bool connected() const { return connected_; }
    const std::string& name() const { return name_; }

private:
    std::unique_ptr<GamepadImpl> impl_;
    GamepadState state_;
    bool connected_ = false;
    std::string name_;
};
