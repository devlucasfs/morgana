#pragma once

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

#include "src/codegen/interface.hpp"
#include "libs.hpp"
#include "samar.hpp"
#include "wasm64-web/runtime.hpp"

/*
 * asmgen.hpp already wrote the module, so there is nothing to assemble or to link. What is here:
 *
 *   program.wasm   the module
 *   carla.js       what it imports from the machine: the console, the time, the files (runtime.hpp)
 *   index.html     all of it in one file, that opens with two clicks: a page can't read another file without a server
 *
 * `libs: "shared:name"` is ./libs/name.js, or ~/.carla/shared/name.js: JavaScript that gives the `extern`s of the
 * program, with `carla.give({ name(...) { ... } })`. A ./web/index.html of the project takes the place of ours:
 * `<!-- carla -->` is where the program goes.
 */
class wasm64_web_behaviour : public behaviour_interface_methods {
public:
    bool supports_libs() const override { return true; }

    void build(char*, std::filesystem::path path, std::string output, std::string) override {
        if( output != "native-bin" ) build_fail("wasm64-web only makes native-bin: the page of a program");
        namespace fs = std::filesystem;
        const std::string module = read(path / "asm.s");
        write(path / "program.wasm", module);
        fs::remove(path / "asm.s");

        std::string script = WASM64_WEB_RUNTIME;
        for( const auto& lib : libs ) script += "\n// " + lib.name + "\n" + read(library(lib.name)) + "\n";
        write(path / "carla.js", script);

        std::string page = WASM64_WEB_PAGE;
        const fs::path own = fs::current_path() / "web" / "index.html";
        if( fs::is_regular_file(own) ) page = read(own);
        const std::string mark = "<!-- carla -->";
        const auto at = page.find(mark);
        if( at == std::string::npos ) build_fail(own.string() + " doesn't have the line `" + mark + "`, where the program goes");
        page.replace(at, mark.size(), "<script>\n" + closed(script) + "</script>\n<script>carla.start(carla.bytes(\"" + base64(module) + "\"));</script>");
        write(path / "index.html", page);
    }

private:
    static std::string read(const std::filesystem::path& p) {
        std::ifstream f(p, std::ios::binary);
        if(! f ) throw std::runtime_error("can't read " + p.string());
        return { std::istreambuf_iterator<char>(f), {} };
    }
    static void write(const std::filesystem::path& p, const std::string& s) {
        std::ofstream f(p, std::ios::binary);
        f.write(s.data(), static_cast<std::streamsize>(s.size()));
        if(! f ) throw std::runtime_error("can't write " + p.string());
    }

    std::filesystem::path library(const std::string& name) const {
        namespace fs = std::filesystem;
        const fs::path here = fs::current_path() / "libs" / (name + ".js");
        if( fs::is_regular_file(here) ) return here;
        if( const char* home = std::getenv("HOME") ) {
            const fs::path shared = fs::path(home) / ".carla" / "shared" / (name + ".js");
            if( fs::is_regular_file(shared) ) return shared;
        }
        throw std::runtime_error("the library `" + name + "` has no " + here.string() + ": in the web, a library is a file of JavaScript");
    }

    // A `</script>` in a text of the script would end it
    static std::string closed(std::string s) {
        for( std::size_t at = 0; (at = s.find("</script", at)) != std::string::npos; at += 9 ) s.replace(at, 2, "<\\/");
        return s;
    }

    static std::string base64(const std::string& s) {
        static const char* digits = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        std::string r;
        r.reserve(s.size() * 4 / 3 + 4);
        for( std::size_t i = 0; i < s.size(); i += 3 ) {
            const std::size_t left = s.size() - i;
            auto byte = [&](std::size_t k) { return k < left ? static_cast<unsigned>(static_cast<unsigned char>(s[i + k])) : 0u; };
            const unsigned v = byte(0) << 16 | byte(1) << 8 | byte(2);
            r += digits[v >> 18];
            r += digits[v >> 12 & 63];
            r += left > 1 ? digits[v >> 6 & 63] : '=';
            r += left > 2 ? digits[v & 63] : '=';
        }
        return r;
    }
};
