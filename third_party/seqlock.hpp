#pragma once

#include <atomic>

// Lock-free single-writer / multi-reader synchronization primitive.
// The writer never blocks. Readers retry if they observe a torn read.
// Suitable for small, trivially-copyable structs shared between RT threads.
//
// Guarantees: the value returned by load() was at some point fully written
// by store(). No mutex, no allocation, no syscall.
template<typename T>
class SeqLock {
public:
    void store(const T& value)
    {
        // Odd sequence = write in progress
        seq_.fetch_add(1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        data_ = value;
        std::atomic_thread_fence(std::memory_order_release);
        seq_.fetch_add(1, std::memory_order_relaxed);
    }

    T load() const
    {
        T result;
        uint32_t s0;
        do {
            s0 = seq_.load(std::memory_order_acquire);
            if (s0 & 1u) continue;          // writer active, spin
            result = data_;
            std::atomic_thread_fence(std::memory_order_acquire);
        } while (seq_.load(std::memory_order_relaxed) != s0);
        return result;
    }

private:
    alignas(64) T data_{};
    std::atomic<uint32_t> seq_{0};
};
