// OpenGL (WGL) presentation backend for the PC window.
//
// Uploads the emulated GS picture to a texture and lets the GPU scale/filter it into the
// client area (aspect-correct letterboxing included). Uses only OpenGL 1.1 entry points
// so it works with Microsoft's opengl32 without an extension loader; any failure lets the
// caller fall back to the software GDI path.
#pragma once

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "../src/frontend.h"

#include <string>
#include <vector>

class GlRenderer {
public:
    GlRenderer() = default;
    ~GlRenderer();
    GlRenderer(const GlRenderer&) = delete;
    GlRenderer& operator=(const GlRenderer&) = delete;

    // Creates/recreates the GL context for hwnd. The pixel format is set only once per window.
    bool init(HWND hwnd);
    void shutdown();
    bool ready() const { return hwnd_ != nullptr && dc_ != nullptr && ctx_ != nullptr; }

    // Draws the 0x00RRGGBB source picture (sw x sh) with the requested aspect/filter and swaps.
    bool present(const u32* src, int sw, int sh, int aspect, int filter, int client_w, int client_h);

    const std::string& error() const { return error_; }

private:
    HWND hwnd_ = nullptr;
    HDC dc_ = nullptr;
    HGLRC ctx_ = nullptr;
    unsigned tex_ = 0;
    int tex_w_ = 0, tex_h_ = 0;
    bool pixel_format_set_ = false;
    std::vector<u32> rgba_;
    std::string error_;
};
