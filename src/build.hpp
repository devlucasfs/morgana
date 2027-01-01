#pragma once

#include <cstdio>
#include <filesystem>

#include "general.hpp"
#include "libs.hpp"
#include "cache.hpp"

#include "recognize/lexer.hpp"
#include "recognize/parser.hpp"
#include "codegen/make.hpp"

extern "C"
void mangled(build) (cstring cfile, cstring ctarget, cstring extensor, cstring sake, cstring extra, cstring format, cstring clibs) try_pattern({
    std::string file(cfile);
    std::string target(ctarget);

    auto libs = parse_libs(clibs ? clibs : "");

    std::filesystem::path target_folder(target);
    std::filesystem::path file_path(file);
    auto asm_file  = target_folder / "asm.s";
    const code_cache cache(file_path, extensor, extra ? extra : "");
    if( cache.give(asm_file) ) std::cout << "morgana: cached" << std::endl;     // Carla looks for this line
    else {
        auto output    = std::fopen(asm_file.string().c_str(), "w+");   // c_str() is wchar_t* on Windows
        ir_word        = behaviours(extensor)->index_sz;
        chosen_cpu     = extra ? extra : "";
        auto tks       = lexer(file_path);
        auto ins       = parser(file_path, tks);

        codegen(extensor, output, ins);
        std::fclose(output);
        cache.keep(asm_file);
    }

    auto behaviour = behaviours(extensor);

    if((! libs.empty() ) && (! behaviour->supports_libs() ))
        throw std::runtime_error(std::string("Libs are not supported for the `") + extensor + "` target yet.");

    behaviour->libs = libs;
    behaviour->build((char*)sake, target_folder, format, extra);
})
