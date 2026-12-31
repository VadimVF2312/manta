// OpenGL ES 2 (EGL) presentation backend for the Switch frontend.
//
// Presents the GS picture as a GPU-textured quad on the console display (nwindowGetDefault),
// with hardware scaling/filtering and aspect letterboxing. The menu and settings keep using
// the libnx framebuffer; EGL takes over the window only while a game is running.
#pragma once

#include "../src/common.h"

#include <string>

class SwitchGlRenderer {
public:
    SwitchGlRenderer();
    ~SwitchGlRenderer();
    SwitchGlRenderer(const SwitchGlRenderer&) = delete;
    SwitchGlRenderer& operator=(const SwitchGlRenderer&) = delete;

    // Requires that the libnx framebuffer has been closed and NWindow dimensions are set.
    bool init();
    void shutdown();
    bool ready() const;
    int width() const;
    int height() const;
    const std::string& error() const;

    bool present(const u32* src, int sw, int sh, int aspect, int filter, int fps, bool show_fps);

private:
    struct Impl;
    Impl* impl_ = nullptr;
};
