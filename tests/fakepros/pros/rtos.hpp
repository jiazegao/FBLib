#pragma once

// Host stand-in for PROS's RTOS API (tests only). Tasks are real threads, but
// time is virtual: it only moves forward when every task is blocked (in
// delay(), waiting for a notification or for a mutex). A 15 s routine
// therefore runs in milliseconds, and the physics in tests/sim advance with
// the same clock. See tests/fakepros/kernel.cpp.

#include <cmath>
#include <cstdint>
#include <functional>
#include <type_traits>
#include <utility>

#define TASK_PRIORITY_MAX 16
#define TASK_PRIORITY_MIN 1
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_DEFAULT 0x2000
#define TASK_STACK_DEPTH_MIN 0x200
#define TIMEOUT_MAX ((std::uint32_t)0xffffffffUL)

#ifndef PROS_ERR
#define PROS_ERR (INT32_MAX)
#endif
#ifndef PROS_ERR_F
#define PROS_ERR_F (INFINITY)
#endif

namespace pros {

using task_t = void*;

enum task_state_e_t {
    E_TASK_STATE_RUNNING = 0,
    E_TASK_STATE_READY,
    E_TASK_STATE_BLOCKED,
    E_TASK_STATE_SUSPENDED,
    E_TASK_STATE_DELETED,
    E_TASK_STATE_INVALID
};

std::uint32_t millis();
std::uint64_t micros();
void delay(std::uint32_t milliseconds);

namespace c {
task_t task_get_current();
std::uint32_t millis();
std::uint64_t micros();
void delay(std::uint32_t milliseconds);
void task_delay(std::uint32_t milliseconds);
}  // namespace c

class Task {
public:
    template <class F, class = std::enable_if_t<std::is_invocable_v<F&>>>
    explicit Task(F&& function, std::uint32_t prio = TASK_PRIORITY_DEFAULT,
                  std::uint16_t stackDepth = TASK_STACK_DEPTH_DEFAULT, const char* name = "")
        : Task(Spawn{}, std::function<void()>(std::forward<F>(function)), name) {
        (void)prio;
        (void)stackDepth;
    }

    template <class F, class = std::enable_if_t<std::is_invocable_v<F&>>>
    Task(F&& function, const char* name)
        : Task(Spawn{}, std::function<void()>(std::forward<F>(function)), name) {}

    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;

    /// Drops the handle; a task that is still running keeps running.
    ~Task();

    /// Only supported for a task that has already finished (the host kernel
    /// cannot kill a thread): anything else aborts the test run.
    void remove();
    std::uint32_t get_state();
    std::uint32_t notify();

    static std::uint32_t notify_take(bool clearOnExit, std::uint32_t timeout);
    static void delay(std::uint32_t milliseconds);
    static void delay_until(std::uint32_t* prevTime, std::uint32_t delta);

private:
    struct Spawn {};
    Task(Spawn, std::function<void()> fn, const char* name);
    void* mCtl;
};

class Mutex {
public:
    Mutex();
    ~Mutex();
    Mutex(const Mutex&) = delete;
    Mutex(Mutex&&) = delete;
    Mutex& operator=(const Mutex&) = delete;
    Mutex& operator=(Mutex&&) = delete;

    bool take();
    bool take(std::uint32_t timeout);
    bool give();
    void lock();
    void unlock();
    [[nodiscard]] bool try_lock();

private:
    void* mCtl;
};

/// A mutex its holder can take again (each take needs its give), as PROS's
class RecursiveMutex {
public:
    RecursiveMutex();
    ~RecursiveMutex();
    RecursiveMutex(const RecursiveMutex&) = delete;
    RecursiveMutex(RecursiveMutex&&) = delete;
    RecursiveMutex& operator=(const RecursiveMutex&) = delete;
    RecursiveMutex& operator=(RecursiveMutex&&) = delete;

    bool take();
    bool take(std::uint32_t timeout);
    bool give();
    void lock();
    void unlock();
    [[nodiscard]] bool try_lock();

private:
    void* mCtl;
};

}  // namespace pros
