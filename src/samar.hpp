#pragma once
#include <string>

extern "C" {
    typedef void SamarState;
    SamarState *__samar_load(char *file);
    void __samar_push_arg(SamarState *state, char *name, char *value);
    void __samar_call_runner(SamarState *state, char *runner);
}

/// A path for the commands of the Sake: what the shell would split or change (a space, a `$`) goes in quotes.
inline std::string shell_path(const std::string &s) {
    const auto plain = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-+=./:@%,";
#ifdef _WIN32
    if( s.find_first_not_of(std::string(plain) + "\\~") == std::string::npos ) return s;
    return "\"" + s + "\"";
#else
    if( s.find_first_not_of(plain) == std::string::npos ) return s;
    std::string r = "'";
    for( char c : s ) {
        if( c == '\'' ) r += "'\\''";
        else            r += c;
    }
    return r + "'";
#endif
}

inline void samar_path(SamarState *state, const char *name, const std::string &path) {
    __samar_push_arg(state, (char*) name, (char*) shell_path(path).c_str());
}
