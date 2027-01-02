// Real-time stereo 48 kHz 16-bit PCM audio output for the PC frontend.
#pragma once

#include "common.h"
#include <cstddef>

namespace manta_pc {

class AudioOut {
public:
    AudioOut() = default;
    ~AudioOut() { close(); }

    AudioOut(const AudioOut&) = delete;
    AudioOut& operator=(const AudioOut&) = delete;

    // Open the system audio device (48 kHz, 2 channels, signed 16-bit PCM).
    bool open();
    void close();
    bool is_open() const;

    // Enqueue interleaved stereo 16-bit frames; never blocks the emulator thread.
    void push(const s16* samples, size_t frames);

private:
    struct Impl;
    Impl* impl = nullptr;
};

}  // namespace manta_pc
