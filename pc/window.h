// Win32 game window with a settings menu.
#pragma once

#include "../src/system.h"
#include "../src/frontend.h"

#include <string>

struct WindowOptions {
    std::string config;     // settings file
    int scale = 0;          // > 0: window size of 640x480 * scale for this run only
    bool fullscreen = false;  // start in full screen for this run only
    int renderer = -1;      // -1 = from settings, else frontend::Renderer for this run only
    u32 frames = 0;         // stop after this many vblanks (0 = run until closed)
};

// Runs the machine until it exits or the window is closed. Returns false without a window.
bool run_window(System& sys, const WindowOptions& options);
