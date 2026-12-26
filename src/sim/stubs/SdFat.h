#pragma once
#include <Arduino.h>
#include <stdio.h>
#include <sys/stat.h>
#include <dirent.h>
#include <direct.h>
#include <string>

#ifndef O_READ
#define O_READ   0x01
#define O_RDONLY 0x01
#define O_WRITE  0x02
#define O_WRONLY 0x02
#define O_RDWR   0x03
#define O_CREAT  0x04
#define O_TRUNC  0x08
#define O_APPEND 0x10
#endif
#define SD_SCK_MHZ(x) (x)

static inline std::string sim_join_root(const char* root, const char* path) {
    std::string p = path ? path : "";
    while (!p.empty() && (p[0] == '/' || p[0] == '\\')) p.erase(p.begin());
    std::string out = root;
    if (!p.empty()) {
        if (!out.empty() && out.back() != '/') out += "/";
        out += p;
    }
    return out;
}

class FsFile {
    FILE* fp = nullptr;
    DIR*  dp = nullptr;
    std::string full_path;
    std::string base_name;
    bool is_dir = false;
public:
    FsFile() = default;
    FsFile(const FsFile&) = delete;
    FsFile& operator=(const FsFile&) = delete;
    FsFile(FsFile&& o) noexcept : fp(o.fp), dp(o.dp), full_path(std::move(o.full_path)), base_name(std::move(o.base_name)), is_dir(o.is_dir) {
        o.fp = nullptr; o.dp = nullptr; o.is_dir = false;
    }
    FsFile& operator=(FsFile&& o) noexcept {
        if (this != &o) {
            close();
            fp = o.fp; dp = o.dp; full_path = std::move(o.full_path); base_name = std::move(o.base_name); is_dir = o.is_dir;
            o.fp = nullptr; o.dp = nullptr; o.is_dir = false;
        }
        return *this;
    }
    ~FsFile() { close(); }

    bool open(const char* path, int flags = O_READ) { return openPath(sim_join_root("sd_mirror", path), flags); }
    bool open(const String& path, int flags = O_READ) { return open(path.c_str(), flags); }

    bool openPath(const std::string& path, int flags = O_READ) {
        close();
        full_path = path;
        size_t sl = path.find_last_of("/\\");
        base_name = (sl == std::string::npos) ? path : path.substr(sl + 1);

        struct stat st;
        if (stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) {
            dp = opendir(path.c_str());
            is_dir = (dp != nullptr);
            return is_dir;
        }
        const char* mode = "rb";
        if ((flags & O_WRITE) && (flags & O_TRUNC)) mode = "w+b";
        else if (flags & O_APPEND) mode = "a+b";
        else if (flags & O_WRITE) mode = "r+b";
        fp = fopen(path.c_str(), mode);
        if (!fp && (flags & (O_WRITE | O_CREAT))) fp = fopen(path.c_str(), "w+b");
        return fp != nullptr;
    }

    void close() {
        if (fp) { fclose(fp); fp = nullptr; }
        if (dp) { closedir(dp); dp = nullptr; }
        is_dir = false;
    }

    explicit operator bool() const { return fp != nullptr || dp != nullptr; }
    bool isOpen() const { return fp != nullptr || dp != nullptr; }
    bool isDirectory() const { return is_dir; }
    bool isDir() const { return is_dir; }

    size_t read(void* buf, size_t n) { return fp ? fread(buf, 1, n, fp) : 0; }
    int read() { return fp ? fgetc(fp) : -1; }
    size_t write(const void* buf, size_t n) { return fp ? fwrite(buf, 1, n, fp) : 0; }
    size_t write(uint8_t b) { return fp ? fwrite(&b, 1, 1, fp) : 0; }
    void flush() { if (fp) fflush(fp); }

    bool seek(uint64_t pos) { return fp && fseek(fp, (long)pos, SEEK_SET) == 0; }
    bool seekSet(uint64_t pos) { return seek(pos); }
    bool seekCur(int64_t off) { return fp && fseek(fp, (long)off, SEEK_CUR) == 0; }
    bool seekEnd(int64_t off = 0) { return fp && fseek(fp, (long)off, SEEK_END) == 0; }
    uint64_t position() const { return fp ? (uint64_t)ftell(fp) : 0; }
    uint64_t curPosition() const { return position(); }

    uint64_t size() const {
        if (!fp) return 0;
        long cur = ftell(fp);
        fseek(fp, 0, SEEK_END);
        long sz = ftell(fp);
        fseek(fp, cur, SEEK_SET);
        return sz > 0 ? (uint64_t)sz : 0;
    }
    uint64_t fileSize() const { return size(); }
    int available() const {
        if (!fp) return 0;
        uint64_t s = size(), p = position();
        return (s > p) ? (int)(s - p) : 0;
    }

    const char* name() const { return base_name.c_str(); }
    size_t getName(char* buf, size_t len) const {
        if (!buf || len == 0) return 0;
        strncpy(buf, base_name.c_str(), len - 1);
        buf[len - 1] = '\0';
        return strlen(buf);
    }

    FsFile openNextFile() {
        FsFile child;
        if (!dp) return child;
        struct dirent* ent;
        while ((ent = readdir(dp)) != nullptr) {
            if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;
            std::string p = full_path + "/" + ent->d_name;
            child.openPath(p, O_READ);
            return child;
        }
        return child;
    }
};

using File32 = FsFile;

class SdFs {
public:
    bool begin(int = 0, int = 0) { _mkdir("sd_mirror"); return true; }
    bool exists(const char* path) {
        struct stat st;
        return stat(sim_join_root("sd_mirror", path).c_str(), &st) == 0;
    }
    bool exists(const String& path) { return exists(path.c_str()); }
    bool mkdir(const char* path, bool = true) {
        std::string full = sim_join_root("sd_mirror", path);
        std::string acc;
        for (size_t i = 0; i < full.size(); ++i) {
            acc.push_back(full[i]);
            if (full[i] == '/' || full[i] == '\\' || i + 1 == full.size()) _mkdir(acc.c_str());
        }
        return true;
    }
    bool mkdir(const String& p, bool pFlag = true) { return mkdir(p.c_str(), pFlag); }
    bool remove(const char* path) { return ::remove(sim_join_root("sd_mirror", path).c_str()) == 0; }
    bool remove(const String& path) { return remove(path.c_str()); }
    bool rename(const char* oldP, const char* newP) {
        return ::rename(sim_join_root("sd_mirror", oldP).c_str(), sim_join_root("sd_mirror", newP).c_str()) == 0;
    }
    FsFile open(const char* path, int flags = O_READ) {
        FsFile f; f.openPath(sim_join_root("sd_mirror", path), flags); return f;
    }
    FsFile open(const String& path, int flags = O_READ) { return open(path.c_str(), flags); }
};

using SdFat = SdFs;

