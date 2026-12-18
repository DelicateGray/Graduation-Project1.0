#pragma once

#include <windows.h>
#include <string>

namespace rp_sim {

inline bool file_exists(const std::string &path) {
    const DWORD attr = GetFileAttributesA(path.c_str());
    return (attr != INVALID_FILE_ATTRIBUTES) && !(attr & FILE_ATTRIBUTE_DIRECTORY);
}

inline bool ensure_directories(const std::string &path) {
    if (path.empty()) return true;
    std::string cur;
    cur.reserve(path.size());
    for (size_t i = 0; i < path.size(); ++i) {
        char c = path[i];
        if (c == '/') c = '\\';
        cur.push_back(c);
        if (c == '\\' && cur.size() > 1 && !(cur.size() == 3 && cur[1] == ':')) {
            CreateDirectoryA(cur.c_str(), nullptr);
        }
    }
    if (CreateDirectoryA(cur.c_str(), nullptr)) return true;
    const DWORD attr = GetFileAttributesA(cur.c_str());
    return (attr != INVALID_FILE_ATTRIBUTES) && (attr & FILE_ATTRIBUTE_DIRECTORY);
}

inline void remove_tree_best_effort(const std::string &dir) {
    if (dir.empty()) return;
    std::string pattern = dir + "\\*";
    for (char &c : pattern) if (c == '/') c = '\\';
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA(pattern.c_str(), &fd);
    if (h != INVALID_HANDLE_VALUE) {
        do {
            const char *name = fd.cFileName;
            if (name[0] == '.' && (name[1] == '\0' || (name[1] == '.' && name[2] == '\0'))) continue;
            std::string sub = dir + "\\" + name;
            for (char &c : sub) if (c == '/') c = '\\';
            if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
                remove_tree_best_effort(sub);
            } else {
                SetFileAttributesA(sub.c_str(), FILE_ATTRIBUTE_NORMAL);
                DeleteFileA(sub.c_str());
            }
        } while (FindNextFileA(h, &fd));
        FindClose(h);
    }
    std::string d_win = dir;
    for (char &c : d_win) if (c == '/') c = '\\';
    RemoveDirectoryA(d_win.c_str());
}

} // namespace rp_sim
