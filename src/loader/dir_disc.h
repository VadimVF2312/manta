// Directory-backed "disc" (extracted PS2 image) reader shared by the PC and
// Switch frontends. Paths are resolved like on the original disc: '\' separators,
// optional "cdrom0:"/drive prefix, ";1" version suffix, and case-insensitive names.
#pragma once
#include "../common.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#if !defined(_WIN32)
#include <dirent.h>
#include <sys/stat.h>
#endif

struct DirDisc {
    std::string root;

    static std::string normalize(const std::string& rel) {
        std::string p = rel;
        for (char& c : p) if (c == '\\') c = '/';
        size_t colon = p.find(':');
        if (colon != std::string::npos && colon < 16) p = p.substr(colon + 1);
        size_t semi = p.find(';');
        if (semi != std::string::npos) p.resize(semi);
        while (!p.empty() && p.front() == '/') p.erase(p.begin());
        return p;
    }

    static bool path_exists(const std::string& path) {
#if defined(_WIN32)
        std::ifstream f(path, std::ios::binary);
        return (bool)f;
#else
        struct stat st;
        return stat(path.c_str(), &st) == 0;
#endif
    }

#if !defined(_WIN32)
    static bool find_ci(const std::string& dir, const std::string& name, std::string& found) {
        DIR* d = opendir(dir.empty() ? "." : dir.c_str());
        if (!d) return false;
        std::string want = name;
        for (char& c : want) c = (char)std::tolower((unsigned char)c);
        while (struct dirent* e = readdir(d)) {
            std::string n = e->d_name;
            if (n == "." || n == "..") continue;
            std::string low = n;
            for (char& c : low) c = (char)std::tolower((unsigned char)c);
            if (low == want) {
                found = n;
                closedir(d);
                return true;
            }
        }
        closedir(d);
        return false;
    }
#endif

    // Resolve a guest-style disc path to a host path inside root.
    bool resolve(const std::string& rel, std::string& full) const {
        std::string p = normalize(rel);
        std::string cur = root;
        while (!cur.empty() && (cur.back() == '/' || cur.back() == '\\')) cur.pop_back();
        size_t pos = 0;
        while (pos < p.size()) {
            size_t slash = p.find('/', pos);
            std::string comp = p.substr(pos, slash == std::string::npos ? std::string::npos : slash - pos);
            pos = (slash == std::string::npos) ? p.size() : slash + 1;
            if (comp.empty() || comp == ".") continue;
            std::string exact = cur + "/" + comp;
            if (path_exists(exact)) {
                cur = exact;
                continue;
            }
#if !defined(_WIN32)
            std::string found;
            if (!find_ci(cur, comp, found)) return false;
            cur += "/" + found;
#else
            // Windows file systems are case-insensitive; a failed probe means the file
            // really is missing.
            return false;
#endif
        }
        full = cur;
        return true;
    }

    bool exists(const std::string& rel) const {
        std::string full;
        return resolve(rel, full);
    }

    bool read(const std::string& rel, std::vector<u8>& out) const {
        out.clear();
        std::string full;
        if (!resolve(rel, full)) return false;
        std::ifstream f(full, std::ios::binary);
        if (!f) return false;
        f.seekg(0, std::ios::end);
        std::streamoff n = f.tellg();
        if (n < 0) return false;
        f.seekg(0, std::ios::beg);
        out.resize((size_t)n);
        if (n && !f.read((char*)out.data(), n)) {
            out.clear();
            return false;
        }
        return true;
    }

    bool file_size(const std::string& rel, u64& out) const {
        out = 0;
        std::string full;
        if (!resolve(rel, full)) return false;
#if defined(_WIN32)
        std::ifstream f(full, std::ios::binary | std::ios::ate);
        if (!f) return false;
        std::streamoff n = f.tellg();
        if (n < 0) return false;
        out = (u64)n;
        return true;
#else
        struct stat st;
        if (stat(full.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return false;
        out = (u64)st.st_size;
        return true;
#endif
    }

    bool read_range(const std::string& rel, u64 off, u64 size, std::vector<u8>& out) const {
        out.clear();
        std::string full;
        if (!resolve(rel, full)) return false;
        std::ifstream f(full, std::ios::binary);
        if (!f) return false;
        f.seekg(0, std::ios::end);
        std::streamoff total_s = f.tellg();
        if (total_s < 0) return false;
        u64 total = (u64)total_s;
        u64 n = (off < total) ? std::min<u64>(size, total - off) : 0;
        if (n > (64ull << 20)) n = 64ull << 20;  // match IsoImage's 64 MB limit
        out.resize((size_t)n);
        if (n == 0) return true;
        f.seekg((std::streamoff)off, std::ios::beg);
        if (!f || !f.read((char*)out.data(), (std::streamsize)n)) {
            out.clear();
            return false;
        }
        return true;
    }

    static bool is_directory(const std::string& path) {
#if defined(_WIN32)
        struct stat st;
        if (stat(path.c_str(), &st) != 0) return false;
        return (st.st_mode & S_IFMT) == S_IFDIR;
#else
        struct stat st;
        if (stat(path.c_str(), &st) != 0) return false;
        return S_ISDIR(st.st_mode);
#endif
    }

    // Parse SYSTEM.CNF and return the BOOT2/BOOT path (e.g. "SLUS_123.45" or
    // "cdrom0:\\SLUS_123.45;1" normalized), or empty if unavailable.
    std::string boot_path() const {
        std::vector<u8> cnf;
        if (!read("SYSTEM.CNF", cnf)) return {};
        std::string text((const char*)cnf.data(), cnf.size());
        auto trim = [](const std::string& s) {
            size_t a = 0, b = s.size();
            while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) a++;
            while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) b--;
            return s.substr(a, b - a);
        };
        size_t pos = 0;
        while (pos < text.size()) {
            size_t nl = text.find('\n', pos);
            std::string line = trim(text.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos));
            pos = (nl == std::string::npos) ? text.size() : nl + 1;
            size_t eq = line.find('=');
            if (eq == std::string::npos) continue;
            std::string key = trim(line.substr(0, eq));
            for (char& c : key) c = (char)std::toupper((unsigned char)c);
            if (key == "BOOT2" || key == "BOOT") {
                std::string val = trim(line.substr(eq + 1));
                for (char& c : val) if (c == '\\') c = '/';
                size_t colon = val.find(':');
                if (colon != std::string::npos && colon < 16) val = val.substr(colon + 1);
                while (!val.empty() && val.front() == '/') val.erase(val.begin());
                size_t semi = val.find(';');
                if (semi != std::string::npos) val.resize(semi);
                return val;
            }
        }
        return {};
    }
};
