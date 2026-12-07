typedef char* cstring;

extern void __morgana_build(cstring cfile, cstring ctarget, cstring extensor, cstring sake, cstring extra, cstring format, cstring clibs);
extern void __morgana_upload(const char*, const char*, const char*, const char*, const char*);

int main() {
    __morgana_build(
        "./morgana-env/main.morg",
        "morgana-env/target",
        "llvm-gnu",
        "morgana-env/Sake",
        "", "native-bin", ""
    );

    // __morgana_upload(
    //     "morgana-env/target",
    //     "morgana-env/Sake",
    //     "llvm_gnu-linux",
    //     "",
    //     ""
    // );
}
