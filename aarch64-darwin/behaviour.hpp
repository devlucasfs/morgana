#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include "libs.hpp"
#include "samar.hpp"

/*
 * macOS: on a Mac, clang links with the SDK of Xcode (libSystem). Anywhere else, ld64.lld does,
 * with the SDK of MACOS_SDK (or SDKROOT) when there is one, and otherwise with a description of
 * libSystem made here ({tbd}): every Mach-O executable has to load libSystem, and a program with
 * no extern only needs its name. With that one, an extern is looked up when the program runs
 * (-undefined dynamic_lookup), as nothing here can check it.
 *
 * What the Sake receives besides the usual paths: {libs} (-L, -l, -rpath) and {sys}, what links
 * libSystem when cross compiling.
 */
class aarch64_darwin_behaviour : public behaviour_interface_methods {
public:
    aarch64_darwin_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = (path / "asm.s").string();
        auto  obj     = (path / "m.o").string();
        auto  bin     = (path / "bin").string();
        auto  archive = (path / "archive.a").string();
        auto  shared  = (path / "shared.dylib").string();
        std::string link_flags = linker_flags(output);
        std::string sys = cross_system(path);
        SamarState *samar = __samar_load(sake);
        __samar_push_arg   (samar, (char*) "asm",     (char*) _asm.c_str());
        __samar_push_arg   (samar, (char*) "obj",     (char*) obj.c_str());
        __samar_push_arg   (samar, (char*) "bin",     (char*) bin.c_str());
        __samar_push_arg   (samar, (char*) "archive", (char*) archive.c_str());
        __samar_push_arg   (samar, (char*) "shared",  (char*) shared.c_str());
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_push_arg   (samar, (char*) "sys",     (char*) sys.c_str());
        __samar_call_runner(samar, (char*) ("aarch64::darwin::" + runner(output)).c_str());
    }
private:
    static std::string sh_quote(const std::string &s) {
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }

    // libSystem for ld64.lld (not used on a Mac, where clang knows the SDK)
    static std::string cross_system(const std::filesystem::path& path) {
        for( const char* var : { "MACOS_SDK", "SDKROOT" } )
            if( const char* sdk = std::getenv(var); sdk && *sdk )
                return "-syslibroot " + sh_quote(sdk) + " -lSystem";

        auto tbd = path / "libSystem.tbd";
        std::ofstream(tbd) <<
            "--- !tapi-tbd\n"
            "tbd-version: 4\n"
            "targets: [ arm64-macos ]\n"
            "install-name: '/usr/lib/libSystem.B.dylib'\n"
            "current-version: 1311\n"
            "exports:\n"
            "  - targets: [ arm64-macos ]\n"
            "    symbols: [ dyld_stub_binder ]\n"
            "...\n";
        return sh_quote(tbd.string()) + " -undefined dynamic_lookup";
    }

    // The libs are searched in ./libs and ~/.carla/shared, like on Linux; a dylib is found by
    // the rpath when the program runs.
    std::string linker_flags(const std::string &output) const {
        if( libs.empty() || output == "static-archive" ) return "";

        auto lib_dir = (std::filesystem::current_path() / "libs").string();
        const char* home = std::getenv("HOME");
        auto home_lib = home
            ? (std::filesystem::path(home) / ".carla" / "shared").string()
            : std::string{};

        std::string flags = "-L " + sh_quote(lib_dir);
        if( !home_lib.empty() )
            flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;
        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    has_shared = true;
                    break;
                case lib_kind::static_:
                    // ld64 has no -Bstatic: the archive itself
                    flags += " " + sh_quote(lib_dir + "/lib" + lib.name + ".a");
                    break;
            }
        }
        if( has_shared && output != "static-archive" ) {
            flags += " -rpath " + sh_quote(lib_dir);
            if( !home_lib.empty() )
                flags += " -rpath " + sh_quote(home_lib);
        }
        return flags;
    }
};
