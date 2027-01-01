#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

/*
 * The tables of the passes. They are made again every time the code changes, thousands of times in a big program, and
 * with the ones of the standard library that was most of the time of a build: a piece of memory for each name, and
 * another for each list of places.
 */
namespace ir_passes {

// Where something is used. Almost always few places: up to four don't need memory of their own.
class Places {
    static constexpr std::uint32_t here = 4;
    std::uint32_t count = 0, room = here;
    union { std::size_t few[here]; std::size_t* many; };

    void take(Places& o) noexcept {
        count = o.count;
        room  = o.room;
        if( room == here ) std::memcpy(few, o.few, sizeof few); else many = o.many;
        o.count = 0;
        o.room  = here;
    }
public:
    Places() noexcept {}
    Places(const Places& o) { for( std::size_t x : o ) push_back(x); }
    Places(Places&& o) noexcept { take(o); }
    Places& operator=(Places o) noexcept { if( room != here ) delete[] many; take(o); return *this; }
    ~Places() { if( room != here ) delete[] many; }

    const std::size_t* begin() const { return room == here ? few : many; }
    const std::size_t* end()   const { return begin() + count; }
    std::size_t size()  const { return count; }
    bool        empty() const { return count == 0; }
    std::size_t operator[](std::size_t i) const { return begin()[i]; }
    std::size_t front() const { return begin()[0]; }
    std::size_t back()  const { return begin()[count - 1]; }

    void push_back(std::size_t x) {
        if( count == room ) {
            auto* more = new std::size_t[room * 2];
            std::copy(begin(), end(), more);
            if( room != here ) delete[] many;
            many = more;
            room *= 2;
        }
        (room == here ? few : many)[count++] = x;
    }
};

// name -> V, in the order they came. What is inside never moves, and nothing is taken out.
template<class V>
class NameMap {
public:
    using value_type = std::pair<const std::string, V>;
private:
    struct Slot { std::uint32_t hash = 0, at = 0; };        // at: 1 + the place in `items`, 0 if it's free
    std::deque<value_type> items;
    std::vector<Slot> slots;

    static std::uint32_t hash_of(const std::string& s) {
        std::uint64_t h = s.size() * 0x9E3779B97F4A7C15ull;
        const char* p = s.data();
        std::size_t n = s.size();
        for( ; n >= 8; p += 8, n -= 8 ) { std::uint64_t w; std::memcpy(&w, p, 8); h = (h ^ w) * 0xBF58476D1CE4E5B9ull; h ^= h >> 29; }
        std::uint64_t w = 0;
        for( std::size_t i = 0; i < n; i++ ) w |= static_cast<std::uint64_t>(static_cast<unsigned char>(p[i])) << (i * 8);
        h = (h ^ w) * 0x94D049BB133111EBull;
        return static_cast<std::uint32_t>(h >> 32);
    }

    // the slot that has it, or the free one where it would be
    std::size_t place(const std::string& k, std::uint32_t h) const {
        const std::size_t mask = slots.size() - 1;
        std::size_t i = h & mask;
        while( slots[i].at && (slots[i].hash != h || items[slots[i].at - 1].first != k) ) i = (i + 1) & mask;
        return i;
    }
    void grow() {
        std::vector<Slot> old(slots.empty() ? 16 : slots.size() * 2);
        old.swap(slots);
        const std::size_t mask = slots.size() - 1;
        for( const Slot& s : old ) if( s.at ) {
            std::size_t i = s.hash & mask;
            while( slots[i].at ) i = (i + 1) & mask;
            slots[i] = s;
        }
    }
    template<class... A>
    std::pair<value_type*, bool> add(const std::string& k, A&&... a) {
        if( (items.size() + 1) * 2 > slots.size() ) grow();
        const std::uint32_t h = hash_of(k);
        Slot& s = slots[place(k, h)];
        if( s.at ) return { &items[s.at - 1], false };
        items.emplace_back(std::piecewise_construct, std::forward_as_tuple(k), std::forward_as_tuple(std::forward<A>(a)...));
        s = { h, static_cast<std::uint32_t>(items.size()) };
        return { &items.back(), true };
    }

public:
    // Like an iterator of `unordered_map`, but only to compare with end() and to read.
    value_type* find(const std::string& k) {
        if( items.empty() ) return nullptr;
        const Slot& s = slots[place(k, hash_of(k))];
        return s.at ? &items[s.at - 1] : nullptr;
    }
    const value_type* find(const std::string& k) const { return const_cast<NameMap*>(this)->find(k); }
    value_type* end() const { return nullptr; }

    std::size_t count(const std::string& k) const { return find(k) != nullptr; }
    V& operator[](const std::string& k) { return add(k).first->second; }
    const V& at(const std::string& k) const {
        if( auto* f = find(k) ) return f->second;
        throw std::out_of_range("passes: nothing is known about `" + k + "`");
    }
    template<class... A>
    std::pair<value_type*, bool> emplace(const std::string& k, A&&... a) { return add(k, std::forward<A>(a)...); }

    bool        empty() const { return items.empty(); }
    std::size_t size()  const { return items.size(); }

    // to go through all of it
    const std::deque<value_type>& all() const { return items; }
};

class NameSet {
    NameMap<char> names;
public:
    void insert(const std::string& k) { names.emplace(k, 1); }
    std::size_t count(const std::string& k) const { return names.count(k); }
};

}  // namespace ir_passes
