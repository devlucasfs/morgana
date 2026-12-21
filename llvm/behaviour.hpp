#pragma once

#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include "libs.hpp"
#include "samar.hpp"
// larch_t and extra_key: llvm/asmgen.hpp, which exports.hpp includes before this file

#include <array>
#include <fstream>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

/*
 * Builds the IR of `llvm` for its larch (`--larch:<arch>-<os>` of Carla, the host if none), with
 * the runners of `llvm::<os>` in the Sake. What the Sake receives besides the usual paths:
 *   {triple} {larch} {larch_arch}  the machine;
 *   {cross}       "yes" when the larch isn't the machine that builds (ld.lld links it);
 *   {llc_flags}   what llc needs for the larch (e.g. rv64gc);
 *   {glibc}       Linux only: "yes" (found for the larch: linked), "no" (not found: freestanding)
 *                 or "off" (the `--nolibc` trick). Optional: Carla's programs need no libc;
 *   {crt_begin} {crt_end}  the glibc startup files, -lc and the dynamic loader ("" without it);
 *   {rtlib}       libgcc (or compiler-rt) of the larch when there is one ("" if not): a safety net
 *                 for routines llc may call; the float16 ones are in the IR (F16_IR).
 */
class llvm_ir_behaviour : public behaviour_interface_methods {
public:
    llvm_ir_behaviour() { max_int = 2048; }

    bool supports_libs() const override { return true; }

    // `llvm@<larch>`: int, uint and ptr have the larch's size (4 bytes on the chips)
    void configure(const std::string& spec) override {
        larch    = larch_t::parse(spec);
        index_sz = larch.word();
    }

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        if( larch.chip ) return build_chip(sake, path, output);
        if( larch.core ) return build_core(sake, path, output);

        const larch_t host  = larch_t::host();
        const bool windows  = larch.os == "windows";
        const bool cross    = larch.arch != host.arch || larch.os != host.os;

        auto _asm    = (path / "asm.s").string();
        auto obj     = (path / (windows ? "m.obj" : "m.o")).string();
        auto bin     = (path / (windows ? "bin.exe" : "bin")).string();
        auto archive = (path / "archive.a").string();
        auto shared  = (path / (windows ? "shared.dll" : "shared.so")).string();

        std::string glibc = "no", crt_begin, crt_end;
        if( larch.linux_os() ) {
            if( extra_key(extra, "libc") == "off" ) glibc = "off";
            else if( auto g = find_glibc(larch, cross) ) {
                glibc = "yes";
                if( output == "native-bin" )
                    crt_begin = sh_quote(g->crt1) + " " + sh_quote(g->crti);
                crt_end = "-L " + sh_quote(g->dir) + " -lc";
                if( output == "native-bin" )
                    crt_end += " " + sh_quote(g->crtn) + " -dynamic-linker " + loader(larch);
            }
        }

        std::string link_flags = windows ? windows_flags(output) : linux_flags(output);
        std::string llc_flags  = larch.llc_flags();
        std::string rtlib      = windows ? "" : rt_library(larch, cross).value_or("");
        std::string spec       = larch.name();

        SamarState *samar = __samar_load(sake);
        auto push = [&](const char* k, const std::string& v) { __samar_push_arg(samar, (char*) k, (char*) v.c_str()); };
        push("asm", _asm);       push("obj", obj);         push("bin", bin);
        push("archive", archive); push("shared", shared);  push("libs", link_flags);
        push("triple", larch.triple()); push("larch", spec); push("larch_arch", larch.arch);
        push("cross", cross ? "yes" : "no");
        push("llc_flags", llc_flags);
        push("glibc", glibc);    push("crt_begin", crt_begin); push("crt_end", crt_end);
        push("rtlib", rtlib.empty() ? "" : sh_quote(rtlib));

        __samar_call_runner(samar, (char*) ("llvm::" + larch.os + "::" + runner(output)).c_str());
    }

private:
    larch_t larch = larch_t::host();

    struct glibc_t { std::string dir, crt1, crti, crtn; };

    // ---------------------------------------------------------
    // A bare core (`llvm@armv7em+fp`): Carla's code for any chip with that core, as a static
    // library (`llvm::no_os::static_archive`). The rest is the user's (startup, linker script,
    // vendor HAL): it calls `__carla_start` and gives `__carla_board_write`, `__carla_board_alloc`
    // and `__carla_board_free`; memcpy & co. and the runtime routines (__aeabi_*) come from its
    // toolchain (newlib, libgcc).
    // ---------------------------------------------------------

    void build_core(char *sake, const std::filesystem::path& path, const std::string& output) {
        const core_t& c = *larch.core;
        if( output != "static-archive" )
            throw std::runtime_error("llvm@" + c.name + " is a bare core, with no board to make a " + output
                + " for: use the static-archive output and link it with the startup and linker script of "
                  "your chip, or a chip (e.g. --larch:stm32f405)");

        auto p = [&](const char* f) { return (path / f).string(); };
        SamarState *samar = __samar_load(sake);
        auto push = [&](const char* k, const std::string& v) { __samar_push_arg(samar, (char*) k, (char*) v.c_str()); };
        push("asm", p("asm.s")); push("obj", p("m.o")); push("archive", p("archive.a"));
        push("larch", c.name);   push("triple", c.triple); push("board", "no");
        push("llc_flags", "-mtriple=" + c.triple + " " + c.llc);
        push("rtlib", "");
        __samar_call_runner(samar, (char*) "llvm::no_os::static_archive");
    }

    // ---------------------------------------------------------
    // A chip (`llvm@stm32f405`): its core and its board. Runners of `llvm::no_os` (bare metal: the
    // linker script made here) or `llvm::esp_idf` (an ESP-IDF project made here, with the program
    // as a library).
    // ---------------------------------------------------------

    void build_chip(char *sake, const std::filesystem::path& path, const std::string& output) {
        const chip_t& c = *larch.chip;
        const core_t& core = *larch.core;
        if( output != "native-bin" )
            throw std::runtime_error(std::string("llvm@") + c.name + " only makes native-bin (a firmware); "
                "for a library of its core use --larch:" + core.name + " with static-archive");

        // -mtriple: with the triple only in the module, llc calls __truncdfsf2 & co. on the eabihf
        // core with the floats in VFP registers, which no libgcc or compiler-rt takes there; with
        // it, the EABI's __aeabi_d2f & co., always with the floats in core registers.
        auto p = [&](const char* f) { return (path / f).string(); };
        std::string rtlib = core_rtlib(core).value_or("");

        SamarState *samar = __samar_load(sake);
        auto push = [&](const char* k, const std::string& v) { __samar_push_arg(samar, (char*) k, (char*) v.c_str()); };
        push("asm", p("asm.s")); push("obj", p("m.o"));
        push("larch", c.name);   push("triple", core.triple); push("board", "yes");
        push("llc_flags", "-mtriple=" + core.triple + " " + core.llc);
        push("rtlib", rtlib.empty() ? "" : sh_quote(rtlib));

        if( c.idf ) {
            auto idf = path / "carla-idf";
            write_idf_project(idf);
            push("idf", idf.string()); push("idf_target", c.idf);
            push("lib", (idf / "main" / "libcarla.a").string());
            push("bin", p("flash.bin"));
            __samar_call_runner(samar, (char*) "llvm::esp_idf::native_bin");
            return;
        }

        write_linker_script(c, path / "board.ld");
        push("ld_script", p("board.ld"));
        push("elf", p("firmware.elf")); push("bin", p("firmware.bin")); push("hex", p("firmware.hex"));
        push("cpu_flags", core.gcc);
        __samar_call_runner(samar, (char*) "llvm::no_os::native_bin");
    }

    static void write_file(const std::filesystem::path& f, const std::string& text) {
        std::filesystem::create_directories(f.parent_path());
        std::ifstream in(f);
        std::string old((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        if( old == text ) return;          // unchanged: the IDF doesn't rebuild everything
        std::ofstream(f) << text;
    }

    static std::string hex(std::uint32_t v) {
        char b[16];
        std::snprintf(b, sizeof b, "0x%08X", v);
        return b;
    }

    // Flash: the vector table first (the core reads the stack and reset there), code, constants, and
    // the first values of .data, which the reset (boards/stm32.c) copies to RAM. 1 KiB of RAM is kept
    // for the stack, which starts at the end of RAM; alloc() takes from the end of .bss to there.
    static void write_linker_script(const chip_t& c, const std::filesystem::path& f) {
        write_file(f,
            "/* Made by Morgana (llvm/behaviour.hpp) for " + std::string(c.name) + " */\n"
            "ENTRY(__carla_reset)\n"
            "MEMORY {\n"
            "    FLASH (rx) : ORIGIN = " + hex(c.flash) + ", LENGTH = " + hex(c.flash_len) + "\n"
            "    RAM (rwx)  : ORIGIN = " + hex(c.ram) + ", LENGTH = " + hex(c.ram_len) + "\n"
            "}\n"
            "_estack = ORIGIN(RAM) + LENGTH(RAM);\n"
            "_heap_end = _estack - 0x400;\n"
            "SECTIONS {\n"
            "    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH\n"
            "    .text : { *(.text .text.*) } > FLASH\n"
            "    .rodata : { *(.rodata .rodata.*) . = ALIGN(4); } > FLASH\n"
            "    .ARM.exidx : { *(.ARM.exidx*) } > FLASH\n"
            "    _sidata = LOADADDR(.data);\n"
            "    .data : { . = ALIGN(4); _sdata = .; *(.data .data.*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH\n"
            "    .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss .bss.* COMMON) . = ALIGN(4); _ebss = .; } > RAM\n"
            "    /DISCARD/ : { *(.ARM.attributes) *(.comment) }\n"
            "}\n");
    }

    // An IDF project whose `main` component is the program (libcarla.a, with app_main).
    static void write_idf_project(const std::filesystem::path& idf) {
        write_file(idf / "CMakeLists.txt",
            "cmake_minimum_required(VERSION 3.16)\n"
            "include($ENV{IDF_PATH}/tools/cmake/project.cmake)\n"
            "project(carla)\n");
        write_file(idf / "main" / "CMakeLists.txt",
            "# The program is libcarla.a (made by Morgana); the IDF needs a source to make a component.\n"
            "idf_component_register(SRCS \"carla.c\")\n"
            "target_link_libraries(${COMPONENT_LIB} INTERFACE \"${CMAKE_CURRENT_SOURCE_DIR}/libcarla.a\")\n"
            "target_link_libraries(${COMPONENT_LIB} INTERFACE \"-u app_main\")\n");
        write_file(idf / "main" / "carla.c", "/* app_main is in libcarla.a */\n");
    }

    // The runtime of the core (__aeabi_dadd and the other float and 64-bit routines that llc calls):
    // MORGANA_RTLIB when set, the libgcc of a gcc for it, or clang's compiler-rt.
    static std::optional<std::string> core_rtlib(const core_t& c) {
        if( const char* env = std::getenv("MORGANA_RTLIB"); env && *env ) return std::string(env);
        std::vector<std::string> cmds;
        if( c.arm ) cmds.push_back("arm-none-eabi-gcc " + c.gcc + " -print-libgcc-file-name");
        else {
            cmds.push_back("riscv32-esp-elf-gcc " + c.gcc + " -print-libgcc-file-name");
            cmds.push_back("riscv64-unknown-elf-gcc " + c.gcc + " -print-libgcc-file-name");
        }
        cmds.push_back("clang --target=" + c.triple + " --rtlib=compiler-rt -print-libgcc-file-name");
        for( const auto& cmd : cmds )
            if( auto r = command_output(cmd); r && is_file(*r) ) return *r;
        return std::nullopt;
    }

    static std::string sh_quote(const std::string &s) {
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }

    // stdout of a command, trimmed; nothing when it fails or says nothing
    static std::optional<std::string> command_output(const std::string &command) {
        FILE *pipe = popen((command + " 2>/dev/null").c_str(), "r");
        if( !pipe ) return std::nullopt;

        std::string result;
        std::array<char, 4096> buffer{};
        while( fgets(buffer.data(), buffer.size(), pipe) ) result += buffer.data();

        if( pclose(pipe) != 0 ) return std::nullopt;
        while( !result.empty() && (result.back() == '\n' || result.back() == '\r' || result.back() == ' ') )
            result.pop_back();
        if( result.empty() ) return std::nullopt;
        return result;
    }

    static bool is_file(const std::filesystem::path& p) {
        std::error_code ec;
        return std::filesystem::is_regular_file(p, ec) && !ec;
    }

    // `<cc> -print-file-name=x` answers x itself when it doesn't have it
    static std::optional<std::string> gcc_file(const std::string& cc, const std::string& name) {
        auto r = command_output(cc + " -print-file-name=" + name);
        if( !r || *r == name || !is_file(*r) ) return std::nullopt;
        return std::filesystem::path(*r).lexically_normal().string();
    }

    // The glibc of the larch: the host's (its gcc knows where), or one for cross compiling
    // (its gcc, `<arch>-linux-gnu-gcc`, or its sysroot, e.g. pacman's aarch64-linux-gnu-glibc).
    static std::optional<glibc_t> find_glibc(const larch_t& larch, bool cross) {
        const std::string gnu = larch.arch + "-linux-gnu";
        std::vector<std::string> ccs;
        if( !cross ) ccs.push_back("gcc");
        ccs.push_back(gnu + "-gcc");

        for( const auto& cc : ccs ) {
            auto crt1 = gcc_file(cc, "crt1.o"), crti = gcc_file(cc, "crti.o"), crtn = gcc_file(cc, "crtn.o");
            if( crt1 && crti && crtn )
                return glibc_t{ std::filesystem::path(*crt1).parent_path().string(), *crt1, *crti, *crtn };
        }

        if( !cross ) return std::nullopt;
        for( const std::string dir : { "/usr/" + gnu + "/lib", "/usr/" + gnu + "/usr/lib", "/usr/" + gnu + "/libc/usr/lib" } ) {
            auto f = [&](const char* n) { return (std::filesystem::path(dir) / n).string(); };
            if( is_file(f("crt1.o")) && is_file(f("crti.o")) && is_file(f("crtn.o")) )
                return glibc_t{ dir, f("crt1.o"), f("crti.o"), f("crtn.o") };
        }
        return std::nullopt;
    }

    // Where the loader is on the larch (a path of the machine that runs it, not of this one).
    static std::string loader(const larch_t& larch) {
        if( larch.arch == "aarch64" ) return "/lib/ld-linux-aarch64.so.1";
        if( larch.arch == "riscv64" ) return "/lib/ld-linux-riscv64-lp64d.so.1";
        return "/lib64/ld-linux-x86-64.so.2";
    }

    // libgcc of the larch; for a cross build without its gcc, clang's compiler-rt (when installed).
    static std::optional<std::string> rt_library(const larch_t& larch, bool cross) {
        std::vector<std::string> cmds;
        if( !cross ) cmds.push_back("gcc -print-libgcc-file-name");
        cmds.push_back(larch.arch + "-linux-gnu-gcc -print-libgcc-file-name");
        cmds.push_back("clang --target=" + larch.triple() + " --rtlib=compiler-rt -print-libgcc-file-name");
        for( const auto& c : cmds )
            if( auto r = command_output(c); r && is_file(*r) ) return *r;
        return std::nullopt;
    }

    std::string user_libs(bool rpath) const {
        auto lib_dir = (std::filesystem::current_path() / "libs").string();
        const char *home = std::getenv("HOME");
        auto home_lib = home ? (std::filesystem::path(home) / ".carla" / "shared").string() : std::string{};

        std::string flags = " -L " + sh_quote(lib_dir);
        if( !home_lib.empty() ) flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;
        for( const auto &lib : libs ) {
            switch( lib.kind ) {
                case lib_kind::shared:  flags += " -l" + lib.name; has_shared = true; break;
                case lib_kind::static_: flags += " -Bstatic -l" + lib.name + " -Bdynamic"; break;
            }
        }

        if( rpath && has_shared ) {
            flags += " -rpath " + sh_quote(lib_dir);
            if( !home_lib.empty() ) flags += " -rpath " + sh_quote(home_lib);
        }
        return flags;
    }

    std::string linux_flags(const std::string &output) const {
        if( output == "static-archive" ) return "";
        return user_libs(true);
    }

    // The entry returns to Windows; kernel32 has what the stdlib calls (WriteFile, VirtualAlloc).
    std::string windows_flags(const std::string &output) const {
        if( output == "static-archive" ) return "";
        return user_libs(false) + " -lmsvcrt -lkernel32";
    }
};
