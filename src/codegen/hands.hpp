#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <numeric>
#include <vector>

#ifdef _GLIBCXX_HAS_GTHREADS        // a MinGW with the threads of Windows may not have std::thread
#include <system_error>
#include <thread>
#endif

// Calls `work(k)` for every k of `sizes`, at the same time in many threads, the biggest first. What one of them throws
// is thrown here when all of them end: of many, the one of the smallest k, as if they were done in order.
template<class F>
void many_hands(const std::vector<std::size_t>& sizes, F work) {
    std::vector<std::exception_ptr> errors(sizes.size());
    auto safe = [&](std::size_t k) { try { work(k); } catch(...) { errors[k] = std::current_exception(); } };

#ifdef _GLIBCXX_HAS_GTHREADS
    const std::size_t total = std::accumulate(sizes.begin(), sizes.end(), std::size_t{ 0 });
    std::size_t hands = std::max(1u, std::thread::hardware_concurrency());
    hands = std::min({ hands, sizes.size(), 1 + total / 512 });     // a thread for nothing takes longer than it gives

    std::vector<std::size_t> order(sizes.size());
    std::iota(order.begin(), order.end(), std::size_t{ 0 });
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return sizes[a] > sizes[b]; });

    std::atomic<std::size_t> next{ 0 };
    auto some = [&] { for( std::size_t i; (i = next++) < order.size(); ) safe(order[i]); };
    std::vector<std::thread> others;
    try { for( std::size_t k = 1; k < hands; k++ ) others.emplace_back(some); }
    catch( const std::system_error& ) {}                            // the system gives no more: with the ones there are
    some();
    for( auto& t : others ) t.join();
#else
    for( std::size_t k = 0; k < sizes.size(); k++ ) safe(k);
#endif
    for( auto& e : errors ) if( e ) std::rethrow_exception(e);
}
