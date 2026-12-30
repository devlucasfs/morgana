#include "samar.hpp"
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"

class avr_atmega328p_behaviour : public behaviour_interface_methods {
public:
    avr_atmega328p_behaviour() { index_sz = 2; }   // AVR: 16-bit int and pointers, as in its asmgen (size_of)

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra="arduino") override {
        auto path_elf  = path / "avr.elf",
             path_hex  = path / "avr.hex",
             path_file = path / "asm.s";

        auto elf  = path_elf.string(),
             hex  = path_hex.string(),
             file = path_file.string();

        SamarState *samar = __samar_load(sake);
        auto runner_id = "avr_atmega328p::" + extra + "::" + runner(output);

        __samar_push_arg   (samar, (char*) "elf",  (char*) elf.c_str());
        __samar_push_arg   (samar, (char*) "hex",  (char*) hex.c_str());
        __samar_push_arg   (samar, (char*) "file", (char*) file.c_str());
        __samar_call_runner(samar, (char*) runner_id.c_str());
    }
};
