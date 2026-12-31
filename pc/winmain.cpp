// GUI-subsystem entry point for Manta.exe (no console window on double click).
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shellapi.h>

#include <string>
#include <vector>

int manta_main(int argc, char** argv);

static std::string argv_to_ansi(LPCWSTR w) {
    const int n = WideCharToMultiByte(CP_ACP, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (n <= 0) return std::string();
    std::string s((size_t)n - 1, '\0');
    if (n > 1) WideCharToMultiByte(CP_ACP, 0, w, -1, s.data(), n, nullptr, nullptr);
    return s;
}

int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {
    int argc = 0;
    LPWSTR* wargv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!wargv || argc <= 0) return 1;

    std::vector<std::string> args;
    args.reserve((size_t)argc);
    for (int i = 0; i < argc; i++) args.push_back(argv_to_ansi(wargv[i]));
    LocalFree(wargv);

    std::vector<char*> ptrs;
    ptrs.reserve(args.size() + 1);
    for (std::string& s : args) ptrs.push_back(s.data());
    ptrs.push_back(nullptr);
    return manta_main((int)args.size(), ptrs.data());
}
