// Test runner: runs every registered test (or those whose name contains the
// first argument) and exits non-zero if any failed. A watchdog thread ends
// the run if one test takes too long in real time (code that never blocks
// stops the virtual clock, so a hang would otherwise go unnoticed).

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "fakepros.hpp"
#include "framework/fbtest.hpp"
#include "pros/rtos.hpp"

namespace fbtest {
namespace {

int gFailures = 0;
bool gVerbose = false;
std::vector<std::string> gNotes;
std::atomic<const char*> gRunning{nullptr};
std::atomic<long> gStartedMs{0};

long realMs() {
    using namespace std::chrono;
    return static_cast<long>(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

}  // namespace

std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

void fail(const char* file, int line, const std::string& message) {
    std::printf("    %s:%d: %s\n", file, line, message.c_str());
    gFailures++;
}

std::string format(const char* fmt, ...) {
    char buffer[1024];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    return buffer;
}

void note(const std::string& message) { gNotes.push_back(message); }

}  // namespace fbtest

int main(int argc, char** argv) {
    using namespace fbtest;
    pros::c::task_get_current();  // register the main thread with the kernel first

    const char* filter = nullptr;
    for (int i = 1; i < argc; i++) {
        if (std::strcmp(argv[i], "-v") == 0) gVerbose = true;
        else filter = argv[i];
    }
    const char* limitEnv = std::getenv("FBTEST_TIMEOUT_S");
    const long limitMs = (limitEnv != nullptr ? std::atol(limitEnv) : 120) * 1000;

    std::thread([limitMs] {
        while (true) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            const char* name = gRunning.load();
            if (name != nullptr && realMs() - gStartedMs.load() > limitMs) {
                std::printf("\n[ HANG ] %s ran for more than %ld s of real time\n", name, limitMs / 1000);
                std::fflush(stdout);
                std::_Exit(2);
            }
        }
    }).detach();

    int passed = 0;
    int failed = 0;
    for (const Case& c : registry()) {
        if (filter != nullptr && std::strstr(c.name, filter) == nullptr) continue;
        gNotes.clear();
        const int before = gFailures;
        const std::uint64_t virtualStart = fakepros::nowUs();
        gStartedMs = realMs();
        gRunning = c.name;
        std::printf("[ RUN  ] %s\n", c.name);
        std::fflush(stdout);
        try {
            c.fn();
        } catch (const RequireFailed&) {
        } catch (const std::exception& e) {
            fail(__FILE__, __LINE__, std::string("exception: ") + e.what());
        }
        gRunning = nullptr;
        const bool ok = gFailures == before;
        if (!ok || gVerbose) {
            for (const auto& n : gNotes) std::printf("    note: %s\n", n.c_str());
        }
        std::printf("[ %s ] %s (%.1f s simulated, %ld ms real)\n", ok ? " OK " : "FAIL", c.name,
                    static_cast<double>(fakepros::nowUs() - virtualStart) / 1e6, realMs() - gStartedMs.load());
        std::fflush(stdout);
        (ok ? passed : failed)++;
    }
    if (passed + failed == 0) std::printf("no test matched\n");
    std::printf("\n%d passed, %d failed\n", passed, failed);
    std::fflush(stdout);
    // Skip static destructors: tasks of global objects may still be running.
    std::_Exit(failed == 0 ? 0 : 1);
}
