// PC launcher helpers: game picker window and error box (Windows GUI build).
#pragma once

#include <string>

namespace manta_pc {

// Shows the game launcher on Windows and returns the chosen ISO/folder path, or an
// empty string if the user cancelled. On other platforms it returns an empty string.
std::string pick_game_launcher();

// Shows a modal error box in the GUI build (prints to stderr everywhere else).
void show_error(const std::string& message);

// Directory of the running executable with a trailing separator (empty if unknown).
std::string exe_dir();

}  // namespace manta_pc
