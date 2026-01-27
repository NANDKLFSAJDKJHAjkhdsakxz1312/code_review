#pragma once

#include <atomic>
#include <array>

namespace controller {
template<typename T>
class TripleBuffer {
public:
    TripleBuffer() {
        // 初始化索引，分别指向 0, 1, 2 号缓冲区
        write_idx_.store(0);
        pending_idx_.store(1);
        read_idx_.store(2);
        new_data_available_.store(false);
    }

    // --- Work 线程调用 (1000Hz) ---
    void write(const T& data) {
        // 1. 拿到当前的写缓冲区索引
        int w = write_idx_.load(std::memory_order_relaxed);
        
        // 2. 写入数据 (3KB 拷贝)
        buffers_[w] = data;

        // 3. 将写好的缓冲区与 Pending 交换
        // exchange 返回的是旧的 Pending 索引，我们把它存为下一次写的索引
        int old_pending = pending_idx_.exchange(w, std::memory_order_release);
        write_idx_.store(old_pending, std::memory_order_relaxed);
        
        // 4. 标记有新数据
        new_data_available_.store(true, std::memory_order_relaxed);
    }

    // --- UI 线程调用 (10Hz) ---
    // 返回 true 表示有新数据并已更新，false 表示无新数据
    bool read(T& out_data) {
        if (!new_data_available_.load(std::memory_order_relaxed)) {
            return false; 
        }

        // 1. 将当前的读缓冲区与最新的 Pending 交换
        int r = read_idx_.load(std::memory_order_relaxed);
        int latest_data = pending_idx_.exchange(r, std::memory_order_acquire);
        read_idx_.store(latest_data, std::memory_order_relaxed);
        
        new_data_available_.store(false, std::memory_order_relaxed);

        // 2. 拷贝出数据供 UI 使用
        out_data = buffers_[latest_data];
        return true;
    }

private:
    std::array<T, 3> buffers_;
    std::atomic<int> write_idx_;
    std::atomic<int> pending_idx_;
    std::atomic<int> read_idx_;
    std::atomic<bool> new_data_available_;
};
} // namespace controller