#pragma once

#include <condition_variable>
#include <chrono>
#include <cstddef>
#include <mutex>
#include <queue>
#include <utility>

namespace a1088_capture {

template <typename T>
class BlockingQueue {
 public:
  explicit BlockingQueue(std::size_t max_size = 256) : max_size_(max_size) {}

  bool try_push(T item) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_ || queue_.size() >= max_size_) {
      return false;
    }
    queue_.push(std::move(item));
    condition_.notify_one();
    return true;
  }

  bool try_push_drop_oldest(T item) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_ || max_size_ == 0) {
      return false;
    }
    if (queue_.size() >= max_size_) {
      queue_.pop();
    }
    queue_.push(std::move(item));
    condition_.notify_one();
    return true;
  }

  bool try_pop(T &item) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) {
      return false;
    }
    item = std::move(queue_.front());
    queue_.pop();
    return true;
  }

  template <typename Rep, typename Period>
  bool wait_pop_for(T &item, const std::chrono::duration<Rep, Period> &duration) {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait_for(lock, duration, [this] { return closed_ || !queue_.empty(); });
    if (queue_.empty()) {
      return false;
    }
    item = std::move(queue_.front());
    queue_.pop();
    return true;
  }

  void close() {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
    condition_.notify_all();
  }

  std::size_t size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

 private:
  std::size_t max_size_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::queue<T> queue_;
  bool closed_ = false;
};

}  // namespace a1088_capture
