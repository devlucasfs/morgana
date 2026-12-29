#pragma once

// What every backend does the same way with an `asm`: its text and who is in which register.
// Included by parser.hpp, that has `asm_op`.

// The instructions, one by line. `;` ends one in every machine (avr-as would read a comment), but not
// inside of quotes. `name(k, form)` is what goes in the place of `{k}` or `{k:form}`; `{{` and `}}` are braces.
template<class Name>
std::string asm_text(const asm_op& op, Name name) {
    std::string out, line;
    auto end = [&] {
        const auto a = line.find_first_not_of(" \t\r");
        if( a != std::string::npos ) out += "\t" + line.substr(a, line.find_last_not_of(" \t\r") - a + 1) + "\n";
        line.clear();
    };
    char quote = 0;
    const std::string& t = op.text;
    for( std::size_t i = 0; i < t.size(); i++ ) {
        const char ch = t[i];
        if( (ch == '{' || ch == '}') && i + 1 < t.size() && t[i + 1] == ch ) { line += ch; i++; continue; }
        if( ch == '{' ) {
            const std::size_t close = t.find('}', i);
            const std::string in = t.substr(i + 1, close == std::string::npos ? close : close - i - 1);
            const std::size_t colon = in.find(':');
            const std::string at = in.substr(0, colon), form = colon == std::string::npos ? "" : in.substr(colon + 1);
            if( close == std::string::npos || at.empty() || at.size() > 3 || at.find_first_not_of("0123456789") != std::string::npos )
                throw std::runtime_error("asm: `{" + in + "}` isn't `{0}` or `{0:32}` (a brace of the text is written twice)");
            const std::size_t k = std::stoul(at);
            if( k >= op.parts.size() )
                throw std::runtime_error("asm: there is no operand {" + at + "}: there are " + std::to_string(op.parts.size()));
            line += name(k, form);
            i = close;
            continue;
        }
        if( quote ) { if( ch == '\\' && i + 1 < t.size() ) { line += ch; line += t[++i]; continue; } if( ch == quote ) quote = 0; }
        else if( ch == '"' ) quote = ch;
        else if( ch == ';' || ch == '\n' ) { end(); continue; }
        line += ch;
    }
    end();
    return out;
}

// The names in the text: a function that only an `asm` calls is still used.
inline std::vector<std::string> asm_words(const std::string& text) {
    std::vector<std::string> out;
    std::string word;
    for( std::size_t i = 0; i <= text.size(); i++ ) {
        const unsigned char ch = i < text.size() ? static_cast<unsigned char>(text[i]) : ' ';
        if( std::isalnum(ch) || ch == '_' ) { word += static_cast<char>(ch); continue; }
        if(! word.empty() ) out.push_back(std::move(word));
        word.clear();
    }
    return out;
}

// A label with a name can only be written once in the program: its function isn't copied into others.
// Those with only a number (`1:`, `jnz 1b`) can.
inline bool asm_names_label(const std::string& text) {
    for( std::size_t at = 0; (at = text.find(':', at)) != std::string::npos; at++ ) {
        std::size_t from = at;
        while( from > 0 && (std::isalnum(static_cast<unsigned char>(text[from - 1])) || std::strchr("_.$", text[from - 1])) ) from--;
        if( from == at || (from > 0 && text[from - 1] == '{') ) continue;
        if( text.find_first_not_of("0123456789", from) < at ) return true;
    }
    return false;
}

// Where the operands are, and all the registers that the text can change (theirs too).
struct AsmRegisters {
    std::vector<int> at, lost;
    bool loses(int r) const { return std::find(lost.begin(), lost.end(), r) != lost.end(); }
};

// general, vectors: the registers for `reg` and `vreg`, the best ones first. `find(name, operand)` gives the number of a
// register that was written, or -1 when it's something that is always lost (the flags, the memory); it throws for one
// that can't be used. `width(type)`: how many registers in a row it takes.
template<class Find, class Width>
AsmRegisters asm_registers(const asm_op& op, const std::vector<int>& general, const std::vector<int>& vectors, Find find, Width width) {
    AsmRegisters out;
    out.at.assign(op.parts.size(), -1);
    auto take = [&](int from, int n) { for( int k = 0; k < n; k++ ) if(! out.loses(from + k) ) out.lost.push_back(from + k); };
    auto open = [](const AsmPart& p) { return p.reg == "reg" || p.reg == "vreg"; };

    for( std::size_t k = 0; k < op.parts.size(); k++ ) {
        const auto& p = op.parts[k];
        if( open(p) ) continue;
        const int r = find(p.reg, true), n = width(p.type);
        if( r < 0 ) throw std::runtime_error("codegen: asm: `" + p.reg + "` can't hold an operand");
        for( int i = 0; i < n; i++ )
            if( out.loses(r + i) ) throw std::runtime_error("codegen: asm: two operands in `" + p.reg + "` (one that goes in and comes out is `inout`)");
        out.at[k] = r;
        take(r, n);
    }
    for( const auto& name : op.clobbers ) if( const int r = find(name, false); r >= 0 ) take(r, 1);

    for( std::size_t k = 0; k < op.parts.size(); k++ ) {
        const auto& p = op.parts[k];
        if(! open(p) ) continue;
        const int n = width(p.type);
        for( int r : p.reg == "reg" ? general : vectors ) {
            bool ok = true;
            for( int i = 0; i < n; i++ ) ok &= ! out.loses(r + i);
            if(! ok ) continue;
            out.at[k] = r;
            take(r, n);
            break;
        }
        if( out.at[k] < 0 ) throw std::runtime_error("codegen: asm: there are no more registers for `" + p.reg + "` here");
    }
    return out;
}
