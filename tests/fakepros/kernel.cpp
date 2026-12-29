// Virtual-time RTOS for the host tests.
//
// Every PROS task is a real thread, and the threads really do run at the same
// time (so ThreadSanitizer sees genuine races). Time, however, is virtual:
// a task that calls delay(), waits for a notification or waits for a mutex
// is "blocked", and the clock only moves forward once every task is blocked.
// It then jumps to the earliest wake-up time, stepping the physics (if any)
// in steps of at most 1 ms on the way, and wakes the tasks that are due.
//
// Consequences worth knowing when writing tests:
//  - a test runs as fast as the CPU allows, independent of the times involved;
//  - code that spins without ever blocking stops the clock (the runner's
//    real-time watchdog reports it);
//  - if every task is blocked with nothing scheduled to wake it, that is a
//    deadlock: the kernel prints every task's state and aborts.

#include <algorithm>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "fakepros.hpp"
#include "pros/rtos.hpp"

namespace fakepros {
namespace {

enum class State { Running, Sleeping, WaitNotify, WaitMutex, Done };

const char* stateName(State s) {
    switch (s) {
        case State::Running: return "running";
        case State::Sleeping: return "sleeping";
        case State::WaitNotify: return "waiting for a notification";
        case State::WaitMutex: return "waiting for a mutex";
        case State::Done: return "done";
    }
    return "?";
}

struct TaskCtl {
    std::string name;
    std::function<void()> fn;
    std::thread thread;
    State state{State::Running};
    std::uint64_t wakeUs{UINT64_MAX};
    bool woken{false};
    std::uint32_t notifications{0};
    std::condition_variable cv;
};

struct MutexCtl {
    TaskCtl* owner{nullptr};
    int depth{0};  // RecursiveMutex: takes not yet given back
    std::deque<TaskCtl*> waiters;
};

struct Kernel {
    std::mutex m;
    std::uint64_t nowUs{0};
    int runnable{0};
    std::vector<TaskCtl*> tasks;  // started and not finished
    std::function<void(double)> step;
};

// Never destroyed: tasks may still be running while static destructors run.
Kernel& K() {
    static Kernel* kernel = new Kernel;
    return *kernel;
}

thread_local TaskCtl* tCurrent = nullptr;

using Lock = std::unique_lock<std::mutex>;

/// The calling task. The first thread to use the kernel without being one of
/// its tasks (the test's main thread) is registered on the spot.
TaskCtl* current(Lock&) {
    if (tCurrent == nullptr) {
        auto* t = new TaskCtl;
        t->name = "main";
        K().tasks.push_back(t);
        K().runnable++;
        tCurrent = t;
    }
    return tCurrent;
}

void wake(TaskCtl* t) {
    t->state = State::Running;
    t->wakeUs = UINT64_MAX;
    t->woken = true;
    K().runnable++;
    t->cv.notify_one();
}

[[noreturn]] void deadlock() {
    std::fprintf(stderr, "\nfakepros: deadlock at t=%.3f s, every task is blocked with no wake-up time:\n",
                 static_cast<double>(K().nowUs) / 1e6);
    for (TaskCtl* t : K().tasks) {
        std::fprintf(stderr, "  task '%s': %s\n", t->name.c_str(), stateName(t->state));
    }
    std::fflush(stderr);
    std::abort();
}

/// Called with the kernel lock held once no task is runnable: move the clock
/// to the next wake-up, stepping the physics on the way, and wake the tasks
/// that are due.
void advance(Lock&) {
    Kernel& k = K();
    while (k.runnable == 0) {
        std::uint64_t next = UINT64_MAX;
        for (TaskCtl* t : k.tasks) {
            if (t->state != State::Running) next = std::min(next, t->wakeUs);
        }
        if (next == UINT64_MAX) deadlock();
        while (k.nowUs < next) {
            const std::uint64_t boundary = (k.nowUs / 1000 + 1) * 1000;
            const std::uint64_t target = std::min(next, boundary);
            const double dt = static_cast<double>(target - k.nowUs) * 1e-6;
            k.nowUs = target;
            if (k.step) k.step(dt);
        }
        for (TaskCtl* t : k.tasks) {
            if (t->state != State::Running && t->wakeUs <= k.nowUs) wake(t);
        }
    }
}

/// Block the calling task until something wakes it (or wakeUs passes).
void block(Lock& lk, TaskCtl* t, State state, std::uint64_t wakeUs) {
    t->state = state;
    t->wakeUs = wakeUs;
    t->woken = false;
    K().runnable--;
    if (K().runnable == 0) advance(lk);
    t->cv.wait(lk, [t] { return t->woken; });
}

void taskMain(TaskCtl* t) {
    tCurrent = t;
    t->fn();
    Lock lk(K().m);
    t->state = State::Done;
    K().runnable--;
    auto& tasks = K().tasks;
    tasks.erase(std::remove(tasks.begin(), tasks.end(), t), tasks.end());
    if (K().runnable == 0 && !tasks.empty()) advance(lk);
}

void sleepUntil(std::uint64_t wakeUs) {
    Lock lk(K().m);
    TaskCtl* me = current(lk);
    block(lk, me, State::Sleeping, wakeUs);
}

void sleepMs(std::uint32_t ms) {
    std::uint64_t now;
    {
        Lock lk(K().m);
        now = K().nowUs;
    }
    sleepUntil(now + static_cast<std::uint64_t>(ms) * 1000);
}

std::uint64_t deadlineFor(std::uint32_t timeoutMs) {
    return timeoutMs == TIMEOUT_MAX ? UINT64_MAX : K().nowUs + static_cast<std::uint64_t>(timeoutMs) * 1000;
}

}  // namespace

// ---------------------------------------------------------------------------
// fakepros.hpp
// ---------------------------------------------------------------------------

std::uint64_t nowUs() {
    Lock lk(K().m);
    return K().nowUs;
}

void setWorldStep(std::function<void(double)> step) {
    Lock lk(K().m);
    K().step = std::move(step);
}

int liveTaskCount() {
    Lock lk(K().m);
    return static_cast<int>(K().tasks.size());
}

std::vector<std::string> liveTaskNames() {
    Lock lk(K().m);
    std::vector<std::string> names;
    for (const TaskCtl* t : K().tasks) names.push_back(t->name);
    return names;
}

}  // namespace fakepros

// ---------------------------------------------------------------------------
// pros/rtos.hpp
// ---------------------------------------------------------------------------

namespace pros {

using fakepros::Lock;
using fakepros::MutexCtl;
using fakepros::State;
using fakepros::TaskCtl;

std::uint32_t millis() { return static_cast<std::uint32_t>(fakepros::nowUs() / 1000); }
std::uint64_t micros() { return fakepros::nowUs(); }
void delay(std::uint32_t milliseconds) { fakepros::sleepMs(milliseconds); }

namespace c {
task_t task_get_current() {
    Lock lk(fakepros::K().m);
    return fakepros::current(lk);
}
std::uint32_t millis() { return pros::millis(); }
std::uint64_t micros() { return pros::micros(); }
void delay(std::uint32_t milliseconds) { pros::delay(milliseconds); }
void task_delay(std::uint32_t milliseconds) { pros::delay(milliseconds); }
}  // namespace c

Task::Task(Spawn, std::function<void()> fn, const char* name) {
    Lock lk(fakepros::K().m);
    fakepros::current(lk);  // the creator becomes a task first, if it isn't one
    auto* t = new TaskCtl;
    t->name = (name != nullptr && name[0] != '\0') ? name : "task";
    t->fn = std::move(fn);
    fakepros::K().tasks.push_back(t);
    fakepros::K().runnable++;
    t->thread = std::thread(fakepros::taskMain, t);
    mCtl = t;
}

Task::~Task() {
    auto* t = static_cast<TaskCtl*>(mCtl);
    bool done;
    {
        Lock lk(fakepros::K().m);
        done = t->state == State::Done;
    }
    if (done && t->thread.joinable()) {
        t->thread.join();
        delete t;
    }
    // A task that is still running keeps running (and keeps its control block).
}

void Task::remove() {
    auto* t = static_cast<TaskCtl*>(mCtl);
    Lock lk(fakepros::K().m);
    if (t->state == State::Done) return;
    std::fprintf(stderr, "fakepros: Task::remove() on running task '%s' (the host kernel cannot kill a thread)\n",
                 t->name.c_str());
    std::fflush(stderr);
    std::abort();
}

std::uint32_t Task::get_state() {
    auto* t = static_cast<TaskCtl*>(mCtl);
    Lock lk(fakepros::K().m);
    switch (t->state) {
        case State::Done: return E_TASK_STATE_DELETED;
        case State::Running: return E_TASK_STATE_RUNNING;
        default: return E_TASK_STATE_BLOCKED;
    }
}

std::uint32_t Task::notify() {
    auto* t = static_cast<TaskCtl*>(mCtl);
    Lock lk(fakepros::K().m);
    t->notifications++;
    if (t->state == State::WaitNotify) fakepros::wake(t);
    return 1;
}

std::uint32_t Task::notify_take(bool clearOnExit, std::uint32_t timeout) {
    Lock lk(fakepros::K().m);
    TaskCtl* me = fakepros::current(lk);
    const std::uint64_t deadline = fakepros::deadlineFor(timeout);
    while (me->notifications == 0) {
        if (fakepros::K().nowUs >= deadline) return 0;
        fakepros::block(lk, me, State::WaitNotify, deadline);
    }
    const std::uint32_t value = me->notifications;
    me->notifications = clearOnExit ? 0 : value - 1;
    return value;
}

void Task::delay(std::uint32_t milliseconds) { pros::delay(milliseconds); }

void Task::delay_until(std::uint32_t* prevTime, std::uint32_t delta) {
    const std::uint64_t wake = (static_cast<std::uint64_t>(*prevTime) + delta) * 1000;
    *prevTime += delta;
    if (wake > fakepros::nowUs()) fakepros::sleepUntil(wake);
}

Mutex::Mutex() : mCtl(new MutexCtl) {}

Mutex::~Mutex() { delete static_cast<MutexCtl*>(mCtl); }

bool Mutex::take() { return take(TIMEOUT_MAX); }

bool Mutex::take(std::uint32_t timeout) {
    auto* mx = static_cast<MutexCtl*>(mCtl);
    Lock lk(fakepros::K().m);
    TaskCtl* me = fakepros::current(lk);
    const std::uint64_t deadline = fakepros::deadlineFor(timeout);
    while (mx->owner != nullptr) {
        if (mx->owner == me) {
            std::fprintf(stderr, "fakepros: task '%s' took a pros::Mutex it already holds (deadlock on the brain)\n",
                         me->name.c_str());
            std::fflush(stderr);
            std::abort();
        }
        if (fakepros::K().nowUs >= deadline) return false;
        mx->waiters.push_back(me);
        fakepros::block(lk, me, State::WaitMutex, deadline);
        auto& w = mx->waiters;
        w.erase(std::remove(w.begin(), w.end(), me), w.end());
    }
    mx->owner = me;
    return true;
}

bool Mutex::give() {
    auto* mx = static_cast<MutexCtl*>(mCtl);
    Lock lk(fakepros::K().m);
    mx->owner = nullptr;
    for (TaskCtl* waiter : mx->waiters) {
        if (waiter->state == State::WaitMutex) {
            fakepros::wake(waiter);
            break;
        }
    }
    return true;
}

void Mutex::lock() { take(TIMEOUT_MAX); }

void Mutex::unlock() { give(); }

bool Mutex::try_lock() { return take(0); }

RecursiveMutex::RecursiveMutex() : mCtl(new MutexCtl) {}

RecursiveMutex::~RecursiveMutex() { delete static_cast<MutexCtl*>(mCtl); }

bool RecursiveMutex::take() { return take(TIMEOUT_MAX); }

bool RecursiveMutex::take(std::uint32_t timeout) {
    auto* mx = static_cast<MutexCtl*>(mCtl);
    Lock lk(fakepros::K().m);
    TaskCtl* me = fakepros::current(lk);
    if (mx->owner == me) {
        mx->depth++;
        return true;
    }
    const std::uint64_t deadline = fakepros::deadlineFor(timeout);
    while (mx->owner != nullptr) {
        if (fakepros::K().nowUs >= deadline) return false;
        mx->waiters.push_back(me);
        fakepros::block(lk, me, State::WaitMutex, deadline);
        auto& w = mx->waiters;
        w.erase(std::remove(w.begin(), w.end(), me), w.end());
    }
    mx->owner = me;
    mx->depth = 1;
    return true;
}

bool RecursiveMutex::give() {
    auto* mx = static_cast<MutexCtl*>(mCtl);
    Lock lk(fakepros::K().m);
    if (mx->owner == nullptr) return false;
    if (--mx->depth > 0) return true;
    mx->owner = nullptr;
    for (TaskCtl* waiter : mx->waiters) {
        if (waiter->state == State::WaitMutex) {
            fakepros::wake(waiter);
            break;
        }
    }
    return true;
}

void RecursiveMutex::lock() { take(TIMEOUT_MAX); }

void RecursiveMutex::unlock() { give(); }

bool RecursiveMutex::try_lock() { return take(0); }

}  // namespace pros
