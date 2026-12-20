#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <filesystem>
#include <string>
#include <cstdlib>
#include "libs.hpp"
#include "samar.hpp"

class x86_64_windows_behaviour : public behaviour_interface_methods {
public:
    x86_64_windows_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = (path / "asm.s").string();
        auto  obj     = (path / "m.o").string();
        auto  bin     = (path / "bin.exe").string();
        auto  archive = (path / "archive.a").string();
        auto  shared  = (path / "shared.dll").string();
        std::string link_flags = linker_flags(output);
        SamarState *samar = __samar_load(sake);
        __samar_push_arg   (samar, (char*) "asm",     (char*) _asm.c_str());
        __samar_push_arg   (samar, (char*) "obj",     (char*) obj.c_str());
        __samar_push_arg   (samar, (char*) "bin",     (char*) bin.c_str());
        __samar_push_arg   (samar, (char*) "archive", (char*) archive.c_str());
        __samar_push_arg   (samar, (char*) "shared",  (char*) shared.c_str());
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_call_runner(samar, (char*) ("x86_64::windows::" + runner(output)).c_str());
    }
private:
#if defined(_WIN32)
    static constexpr bool on_windows = true;
#else
    static constexpr bool on_windows = false;
#endif
    // Samar runs the commands with system(): cmd.exe on Windows, where only "..." is a quote
    static std::string sh_quote(const std::string &s) {
        if( on_windows ) return '"' + s + '"';
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }
    // There's no rpath on Windows: a dll is found next to the .exe or in the PATH.
    std::string linker_flags(const std::string &output) const {
        if( output == "static-archive" ) return "";

        std::string flags;
        if(! libs.empty() ) {
            flags += "-L " + sh_quote((std::filesystem::current_path() / "libs").string());
            if( const char* home = std::getenv(on_windows ? "USERPROFILE" : "HOME") )
                flags += " -L " + sh_quote((std::filesystem::path(home) / ".carla" / "shared").string());
        }

        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    break;
                case lib_kind::static_:
                    flags += " -Bstatic -l" + lib.name + " -Bdynamic";
                    break;
            }
        }

        // the native ld doesn't always look in the libraries of its own MSYS2 environment
        if( on_windows )
            if( const char* mingw = std::getenv("MINGW_PREFIX") )
                flags += " -L " + sh_quote(std::string(mingw) + "/lib");

        // always there: the entrypoint needs ExitProcess, and libc is a dll of the system.
        // An import library that nobody uses adds nothing to the binary.
        return flags + " -lmsvcrt -lkernel32";
    }
};
