#pragma once
#include <SdFat.h>

#ifndef FILE_READ
#define FILE_READ   "r"
#define FILE_WRITE  "w"
#define FILE_APPEND "a"
#endif

namespace fs {
    class File : public FsFile {
    public:
        using FsFile::FsFile;
        File(FsFile&& f) : FsFile(std::move(f)) {}
        File openNextFile() { return File(FsFile::openNextFile()); }
    };
}

class SimFFat {
    static int modeToFlags(const char* m) {
        if (!m) return O_READ;
        if (m[0] == 'w') return O_WRITE | O_CREAT | O_TRUNC;
        if (m[0] == 'a') return O_WRITE | O_CREAT | O_APPEND;
        return O_READ;
    }
public:
    bool begin(bool = false) { _mkdir("ffat_mirror"); return true; }
    bool exists(const char* p) { struct stat st; return stat(sim_join_root("ffat_mirror", p).c_str(), &st) == 0; }
    bool exists(const String& p) { return exists(p.c_str()); }
    bool remove(const char* p) { return ::remove(sim_join_root("ffat_mirror", p).c_str()) == 0; }
    bool remove(const String& p) { return remove(p.c_str()); }
    fs::File open(const char* p, const char* mode = FILE_READ) {
        fs::File f; f.openPath(sim_join_root("ffat_mirror", p), modeToFlags(mode)); return f;
    }
    fs::File open(const String& p, const char* mode = FILE_READ) { return open(p.c_str(), mode); }
    size_t totalBytes() { return 4 * 1024 * 1024; }
    size_t usedBytes() { return 0; }
};

inline SimFFat FFat;
