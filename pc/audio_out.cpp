// Real-time stereo 48 kHz 16-bit PCM audio output via Win32 waveOut (winmm.lib).
#include "audio_out.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>

#include <algorithm>
#include <cstring>
#include <mutex>
#include <vector>

namespace manta_pc {

struct AudioOut::Impl {
    static constexpr size_t kNumBufs = 8;
    static constexpr size_t kChunkFrames = 1024;           // ~21.3 ms per buffer at 48 kHz
    static constexpr size_t kRingFrames = 16384;           // ~341 ms ring buffer

    HWAVEOUT hwo = nullptr;
    WAVEHDR hdrs[kNumBufs]{};
    s16 bufs[kNumBufs][kChunkFrames * 2]{};
    bool prepared[kNumBufs]{};

    std::mutex mtx;
    s16 ring[kRingFrames * 2]{};
    size_t rpos = 0, wpos = 0, count = 0;

    void drain_locked() {
        if (!hwo) return;
        for (size_t i = 0; i < kNumBufs; ++i) {
            if (!prepared[i]) continue;
            if (hdrs[i].dwFlags & WHDR_INQUEUE) continue;
            if (count < kChunkFrames) break;
            s16* dst = bufs[i];
            size_t left = kChunkFrames;
            while (left > 0) {
                const size_t n = std::min(left, kRingFrames - rpos);
                std::memcpy(dst, ring + rpos * 2, n * 4);
                dst += n * 2;
                rpos = (rpos + n) % kRingFrames;
                count -= n;
                left -= n;
            }
            hdrs[i].dwBufferLength = (DWORD)(kChunkFrames * 4);
            waveOutWrite(hwo, &hdrs[i], sizeof(WAVEHDR));
        }
    }
};

bool AudioOut::open() {
    close();
    auto* im = new Impl();
    WAVEFORMATEX wf{};
    wf.wFormatTag = WAVE_FORMAT_PCM;
    wf.nChannels = 2;
    wf.nSamplesPerSec = 48000;
    wf.wBitsPerSample = 16;
    wf.nBlockAlign = 4;
    wf.nAvgBytesPerSec = 48000 * 4;
    if (waveOutOpen(&im->hwo, WAVE_MAPPER, &wf, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR) {
        delete im;
        return false;
    }
    for (size_t i = 0; i < Impl::kNumBufs; ++i) {
        im->hdrs[i].lpData = reinterpret_cast<LPSTR>(im->bufs[i]);
        im->hdrs[i].dwBufferLength = (DWORD)(Impl::kChunkFrames * 4);
        if (waveOutPrepareHeader(im->hwo, &im->hdrs[i], sizeof(WAVEHDR)) == MMSYSERR_NOERROR) {
            im->prepared[i] = true;
        }
    }
    impl = im;
    return true;
}

void AudioOut::close() {
    if (!impl) return;
    Impl* im = impl;
    impl = nullptr;
    if (im->hwo) {
        waveOutReset(im->hwo);
        for (size_t i = 0; i < Impl::kNumBufs; ++i) {
            if (im->prepared[i]) waveOutUnprepareHeader(im->hwo, &im->hdrs[i], sizeof(WAVEHDR));
        }
        waveOutClose(im->hwo);
    }
    delete im;
}

bool AudioOut::is_open() const { return impl != nullptr && impl->hwo != nullptr; }

void AudioOut::push(const s16* samples, size_t frames) {
    if (!impl || !samples || !frames) return;
    std::lock_guard<std::mutex> lk(impl->mtx);
    // Keep ring bounded: drop oldest frames if emulator runs ahead of real time.
    if (frames >= Impl::kRingFrames) {
        samples += (frames - Impl::kRingFrames) * 2;
        frames = Impl::kRingFrames;
        impl->rpos = impl->wpos = impl->count = 0;
    } else if (impl->count + frames > Impl::kRingFrames) {
        const size_t drop = (impl->count + frames) - Impl::kRingFrames;
        impl->rpos = (impl->rpos + drop) % Impl::kRingFrames;
        impl->count -= drop;
    }
    size_t left = frames;
    const s16* src = samples;
    while (left > 0) {
        const size_t n = std::min(left, Impl::kRingFrames - impl->wpos);
        std::memcpy(impl->ring + impl->wpos * 2, src, n * 4);
        src += n * 2;
        impl->wpos = (impl->wpos + n) % Impl::kRingFrames;
        impl->count += n;
        left -= n;
    }
    impl->drain_locked();
}

}  // namespace manta_pc

#else

namespace manta_pc {
struct AudioOut::Impl {};
bool AudioOut::open() { return false; }
void AudioOut::close() {}
bool AudioOut::is_open() const { return false; }
void AudioOut::push(const s16*, size_t) {}
}  // namespace manta_pc

#endif
