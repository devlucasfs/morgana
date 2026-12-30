#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include "src/idf.hpp"
#include <filesystem>

#include "samar.hpp"

/*
 * The Xtensas of Espressif, with the ESP-IDF. The code is the same in the two cores (the windowed
 * ABI, and only instructions that both have): what changes is the chip, `-M` in Carla.
 *   xtensa_lx6   esp32
 *   xtensa_lx7   esp32s3 (and esp32: this was the only name when there was only one)
 */
class xtensa_behaviour : public behaviour_interface_methods {
public:
    explicit xtensa_behaviour(std::string name) : name(std::move(name)) { index_sz = 4; }   // 32-bit int and pointers, as in its asmgen (size_of)

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra="esp32") override {
        if( extra.empty() ) extra = "esp32";   // no board in target.eva
        auto idf = path / "carla-idf";
        idf_project::write(idf, "carla-idf", "main.S");
        std::filesystem::copy_file(path / "asm.s", idf / "main" / "main.S", std::filesystem::copy_options::overwrite_existing);

        auto target     = path.string(), file = (path / "asm.s").string(), project = idf.string();
        auto identifier = name + "::" + extra + "::" + runner(output);

        SamarState *samar = __samar_load(sake);
        __samar_push_arg   (samar, (char*) "target", (char*) target.c_str());
        __samar_push_arg   (samar, (char*) "file",   (char*) file.c_str());
        __samar_push_arg   (samar, (char*) "idf",    (char*) project.c_str());
        __samar_call_runner(samar, (char*) identifier.c_str());
    }

private:
    std::string name;
};

class xtensa_lx7_behaviour : public xtensa_behaviour { public: xtensa_lx7_behaviour() : xtensa_behaviour("xtensa_lx7") {} };
