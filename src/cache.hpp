#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <utility>
#include <vector>

/*
 * The code of a program that was already made. The name of each file is made from all that the code depends on: the
 * program in the language of Morgana, the target, the processor and this Morgana. So nothing here gets old: with
 * anything different, the name is another one.
 *
 * Only the code is kept. To assemble and to link is done every time, as it also reads the libraries, the Sake and the
 * tools of the machine, that can change without the program knowing.
 *
 * CARLA_CACHE is the folder. Without it there is no cache, and nothing that goes wrong here stops a build.
 */
class code_cache {
    static constexpr std::uintmax_t max_bytes = 256u << 20;
    static constexpr std::size_t    max_files = 64;

    std::filesystem::path folder, file;

    struct Sum { std::uint64_t a = 0x243F6A8885A308D3ull, b = 0x13198A2E03707344ull; };

    static std::uint64_t mix(std::uint64_t x) {
        x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
        x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
        return x ^ (x >> 31);
    }
    static void add(Sum& s, const std::string& text) {
        const char* p = text.data();
        for( std::size_t left = text.size(); ; p += 8, left -= 8 ) {
            std::uint64_t w = 0;
            std::memcpy(&w, p, std::min<std::size_t>(left, 8));
            s.a = mix(s.a ^ w) + 0x9E3779B97F4A7C15ull;
            s.b = mix(s.b + w * 0xD6E8FEB86659FD93ull) ^ (s.a >> 7);
            if( left <= 8 ) break;
        }
        s.a = mix(s.a ^ text.size());                           // where one text ends and the other starts
        s.b = mix(s.b + text.size());
    }
    static std::string hex(const Sum& s) {
        std::string out;
        for( std::uint64_t x : { s.a, s.b } ) for( int k = 60; k >= 0; k -= 4 ) out += "0123456789abcdef"[x >> k & 15];
        return out;
    }

    static bool read(const std::filesystem::path& p, std::string& out) {
        std::ifstream f(p, std::ios::binary);
        if(! f ) return false;
        out.assign(std::istreambuf_iterator<char>(f), {});
        return ! f.bad();
    }

    // The ones not used for longest go first
    void tidy() const {
        namespace fs = std::filesystem;
        std::vector<std::pair<fs::file_time_type, fs::path>> all;
        std::uintmax_t bytes = 0;
        for( const auto& e : fs::directory_iterator(folder) )
            if( e.path().extension() == ".code" ) { all.push_back({ e.last_write_time(), e.path() }); bytes += e.file_size(); }
        std::sort(all.begin(), all.end());
        std::size_t left = all.size();
        for( const auto& [when, p] : all ) {
            if( left <= max_files && bytes <= max_bytes ) break;
            bytes -= fs::file_size(p);
            fs::remove(p);
            left--;
        }
    }

public:
    code_cache(const std::filesystem::path& program, const std::string& extensor, const std::string& extra) {
        try { file = name(program, extensor, extra); } catch( const std::exception& ) {}
    }

private:
    std::filesystem::path name(const std::filesystem::path& program, const std::string& extensor, const std::string& extra) {
        const char* where = std::getenv("CARLA_CACHE");
        std::string text;
        if(! where || ! *where || ! read(program, text) ) return {};

        std::string cpu;
#if defined(__x86_64__) || defined(_M_X64)
        __builtin_cpu_init();
        cpu += __builtin_cpu_supports("avx2") ? "avx2 " : "";
        cpu += __builtin_cpu_supports("bmi2") ? "bmi2 " : "";
#endif
        Sum s;
        add(s, __DATE__ " " __TIME__);                          // all of Morgana is one file of C++: another build, another time
        add(s, extensor);
        add(s, extra);
        add(s, cpu);
        add(s, text);
        folder = where;
        return folder / (hex(s) + ".code");
    }

public:
    // Writes in `out` the code that was kept. False if there is none.
    bool give(const std::filesystem::path& out) const try {
        std::string text;
        if( file.empty() || ! read(file, text) || text.size() < 32 ) return false;
        const std::string sum = text.substr(0, 32);
        text.erase(0, 32);
        Sum s;
        add(s, text);
        if( hex(s) != sum ) return false;                       // the disk was full, or someone changed it
        std::ofstream f(out, std::ios::binary);
        f.write(text.data(), static_cast<std::streamsize>(text.size()));
        f.close();
        if(! f ) return false;
        std::error_code no;
        std::filesystem::last_write_time(file, std::filesystem::file_time_type::clock::now(), no);
        return true;
    } catch( const std::exception& ) { return false; }

    void keep(const std::filesystem::path& code) const {
        if( file.empty() ) return;
        namespace fs = std::filesystem;
        fs::path half;
        try {
            std::string text;
            if(! read(code, text) ) return;
            Sum s;
            add(s, text);
            fs::create_directories(folder);
            half = file;                                        // another build may be reading: it's there whole, or it isn't
            half += "." + std::to_string(std::random_device{}()) + ".half";
            std::ofstream f(half, std::ios::binary);
            f << hex(s);
            f.write(text.data(), static_cast<std::streamsize>(text.size()));
            f.close();
            if( f ) fs::rename(half, file);
            else fs::remove(half);
            tidy();
        } catch( const std::exception& ) {
            std::error_code no;
            if(! half.empty() ) fs::remove(half, no);
        }
    }
};
