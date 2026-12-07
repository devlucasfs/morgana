
#pragma once

#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include "libs.hpp"
#include "samar.hpp"

#include <filesystem>
#include <string>
#include <cstdlib>
#include <cstdio>
#include <optional>
#include <array>
#include <sstream>

#if defined(_WIN32)
    #include <windows.h>
#endif

class llvm_gnu_behaviour : public behaviour_interface_methods {
public:
    using behaviour_interface_methods::behaviour_interface_methods;

    bool supports_libs() const override {
        return true;
    }

    void build(
        char *sake,
        std::filesystem::path path,
        std::string output,
        std::string extra
    ) override {
        auto _asm     = path / "asm.s";
        auto obj      = path / "m.o";
        auto bin      = path / "bin";
        auto archive  = path / "archive.a";
        auto shared   = path / "shared.so";

        std::string link_flags = linker_flags(output);

        SamarState *samar = __samar_load(sake);

        __samar_push_arg(samar, (char*) "asm",     (char*) _asm.c_str());
        __samar_push_arg(samar, (char*) "obj",     (char*) obj.c_str());
        __samar_push_arg(samar, (char*) "bin",     (char*) bin.c_str());
        __samar_push_arg(samar, (char*) "archive", (char*) archive.c_str());
        __samar_push_arg(samar, (char*) "shared",  (char*) shared.c_str());
        __samar_push_arg(samar, (char*) "libs",    (char*) link_flags.c_str());

        __samar_call_runner(
            samar,
            (char*) ("llvm::gnu::" + runner(output)).c_str()
        );
    }

private:

    static std::string sh_quote(const std::string &s) {
        std::string r = "'";

        for (char c : s) {
            if (c == '\'')
                r += "'\\''";
            else
                r += c;
        }

        return r + "'";
    }

    // ---------------------------------------------------------
    // Execute a command and capture stdout.
    // ---------------------------------------------------------

    static std::optional<std::string> command_output(
        const std::string &command
    ) {
        FILE *pipe = popen(command.c_str(), "r");

        if (!pipe)
            return std::nullopt;

        std::string result;
        std::array<char, 4096> buffer{};

        while (fgets(buffer.data(), buffer.size(), pipe))
            result += buffer.data();

        int status = pclose(pipe);

        if (status != 0)
            return std::nullopt;

        while (!result.empty() &&
               (result.back() == '\n' ||
                result.back() == '\r' ||
                result.back() == ' ')) {
            result.pop_back();
        }

        if (result.empty())
            return std::nullopt;

        return result;
    }

    // ---------------------------------------------------------
    // Discover the glibc dynamic loader.
    // ---------------------------------------------------------

    static std::optional<std::filesystem::path>
    system_dynamic_loader() {

#if defined(__linux__)

        std::string soname;

        #if defined(__x86_64__)
            soname = "ld-linux-x86-64.so.2";
        #elif defined(__aarch64__)
            soname = "ld-linux-aarch64.so.1";
        #elif defined(__i386__)
            soname = "ld-linux.so.2";
        #elif defined(__arm__)
            soname = "ld-linux-armhf.so.3";
        #else
            return std::nullopt;
        #endif

        auto output = command_output("ldconfig -p 2>/dev/null");

        if (!output)
            return std::nullopt;

        std::istringstream stream(*output);
        std::string line;

        while (std::getline(stream, line)) {
            if (line.find(soname) == std::string::npos)
                continue;

            auto pos = line.find("=>");

            if (pos == std::string::npos)
                continue;

            std::string candidate = line.substr(pos + 2);

            auto first = candidate.find_first_not_of(" \t");

            if (first == std::string::npos)
                continue;

            candidate = candidate.substr(first);

            std::filesystem::path loader(candidate);

            std::error_code ec;

            if (std::filesystem::is_regular_file(loader, ec) && !ec) {
                auto canonical = std::filesystem::canonical(loader, ec);

                if (!ec)
                    return canonical;

                return loader;
            }
        }

        return std::nullopt;

#elif defined(_WIN32)

        // Windows uses PE/COFF, not ELF.
        return std::nullopt;

#elif defined(__APPLE__)

        // macOS uses Mach-O and dyld.
        return std::nullopt;

#else

        return std::nullopt;

#endif
    }

    // ---------------------------------------------------------
    // Discover glibc startup objects.
    // ---------------------------------------------------------

    static std::optional<std::filesystem::path>
    gcc_file(const std::string &filename) {

#if defined(__linux__)

        auto result = command_output(
            "gcc -print-file-name=" + filename + " 2>/dev/null"
        );

        if (!result)
            return std::nullopt;

        std::filesystem::path path(*result);

        // GCC returns the filename itself when not found.
        if (path == filename)
            return std::nullopt;

        std::error_code ec;

        if (!std::filesystem::exists(path, ec) || ec)
            return std::nullopt;

        return path;

#else

        return std::nullopt;

#endif
    }

    // ---------------------------------------------------------
    // Build linker flags.
    // ---------------------------------------------------------

    std::string linker_flags(const std::string &output) const {

        if (output == "static-archive")
            return "";

        auto lib_dir =
            (std::filesystem::current_path() / "libs").string();

        const char *home = std::getenv("HOME");

        auto home_lib = home
            ? (std::filesystem::path(home) /
               ".carla" / "shared").string()
            : std::string{};

        std::string flags;

        flags += " -L " + sh_quote(lib_dir);

        if (!home_lib.empty())
            flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;

        for (const auto &lib : libs) {
            switch (lib.kind) {

                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    has_shared = true;
                    break;

                case lib_kind::static_:
                    flags += " -Bstatic -l" + lib.name + " -Bdynamic";
                    break;
            }
        }

        // =====================================================
        // Linux / glibc
        // =====================================================

#if defined(__linux__)

        auto crt1 = gcc_file("crt1.o");
        auto crti = gcc_file("crti.o");
        auto crtn = gcc_file("crtn.o");

        auto loader = system_dynamic_loader();

        // glibc
        flags += " -lc";

        if (output == "native-bin") {

            if (loader) {
                flags += " -dynamic-linker ";
                flags += sh_quote(loader->string());
            }

            // Startup objects.
            if (crt1)
                flags = " " + sh_quote(crt1->string()) + flags;

            if (crti)
                flags = " " + sh_quote(crti->string()) + flags;

            if (crtn)
                flags += " " + sh_quote(crtn->string());
        }

        if (output == "shared-object") {
            flags += " -shared";
        }

        if (has_shared) {
            flags += " -rpath " + sh_quote(lib_dir);

            if (!home_lib.empty())
                flags += " -rpath " + sh_quote(home_lib);
        }

        // =====================================================
        // Windows
        // =====================================================

#elif defined(_WIN32)

        // Windows PE/COFF does not use glibc or ELF loaders.
        // Windows libraries should be provided through the
        // platform-specific linker configuration.

        if (output == "shared-object")
            flags += " -shared";

        (void)has_shared;

        // =====================================================
        // macOS
        // =====================================================

#elif defined(__APPLE__)

        // Mach-O uses dyld.
        // No ELF dynamic linker or glibc.

        if (has_shared) {
            flags += " -rpath " + sh_quote(lib_dir);

            if (!home_lib.empty())
                flags += " -rpath " + sh_quote(home_lib);
        }

        (void)output;

#endif

        return flags;
    }
};
