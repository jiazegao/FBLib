#include "FBLib/Tracking/MclLog.hpp"

#include <cmath>
#include <mutex>

namespace FBLIB {

namespace {

void writeValues(std::FILE* file, const float* values, int count) {
    for (int k = 0; k < count; k++) {
        // (8 significant digits, as 1239E's logs; a NaN reads back as one)
        std::fprintf(file, k == 0 ? "%.8g" : ",%.8g", static_cast<double>(values[k]));
    }
    std::fputc('\n', file);
}

}  // namespace

MclLog::~MclLog() {
    close();
}

bool MclLog::open(const std::string& path) {
    close();
    mFile = std::fopen(path.c_str(), "w");
    if (mFile == nullptr) return false;
    mPath = path;
    mDropped = 0;
    mOpenedMs = pros::millis();
    {
        std::lock_guard<pros::Mutex> lock(mMutex);
        mQueue.clear();
        mQueue.reserve(16);
    }
    mRunning = true;
    mTaskDone = false;
    mOpen = true;
    // (not "MCL" in its name: vexsim takes a task named so for the updates' own)
    mTask = new pros::Task([this]() { run(); }, "FBLib log");
    return true;
}

void MclLog::close() {
    if (!mOpen.exchange(false)) return;
    // The task ends by itself (it may be inside a write): wait for it, then
    // write whatever was queued after its last pass
    mRunning = false;
    const std::uint32_t start = pros::millis();
    while (!mTaskDone.load() && pros::millis() - start < 1000) pros::delay(5);
    if (!mTaskDone.load() && mTask != nullptr) mTask->remove();
    delete mTask;
    mTask = nullptr;
    drain();
    std::fclose(mFile);
    mFile = nullptr;
}

float MclLog::elapsedSeconds() const {
    return static_cast<float>(pros::millis() - mOpenedMs) / 1000.0f;
}

void MclLog::add(const MclLogUpdate& update) {
    if (!mOpen.load()) return;
    std::lock_guard<pros::Mutex> lock(mMutex);
    if (static_cast<int>(mQueue.size()) >= MAX_QUEUED) {
        mDropped++;
        return;
    }
    mQueue.push_back(update);
}

void MclLog::write(std::FILE* file, const MclLogUpdate& u) {
    for (int i = 0; i < u.sensorCount; i++) writeValues(file, &u.sensors[i].mm, 8);
    for (int i = 0; i < u.particleCount; i++) writeValues(file, u.particles[i], 2);
    writeValues(file, &u.time, 1);
    const float estimate[3] = {u.x, u.y, u.theta};
    writeValues(file, estimate, 3);
    writeValues(file, u.stats, MclLogUpdate::STATS);
}

void MclLog::drain() {
    std::vector<MclLogUpdate> batch;
    {
        std::lock_guard<pros::Mutex> lock(mMutex);
        batch.swap(mQueue);
    }
    if (batch.empty() || mFile == nullptr) return;
    for (const MclLogUpdate& update : batch) write(mFile, update);
    std::fflush(mFile);  // a robot switched off loses a tenth of a second at most
}

void MclLog::run() {
    while (mRunning.load()) {
        drain();
        pros::delay(WRITE_PERIOD_MS);
    }
    mTaskDone = true;
}

std::string MclLog::nextPath(const std::string& folder) {
    const std::string counter = folder + "/DATA.1239e";
    int count = 0;
    if (std::FILE* in = std::fopen(counter.c_str(), "r")) {
        if (std::fscanf(in, "%d", &count) != 1 || count < 0) count = 0;
        std::fclose(in);
    }
    count++;
    std::FILE* out = std::fopen(counter.c_str(), "w");
    if (out == nullptr) return "";
    std::fprintf(out, "%d", count);
    std::fclose(out);
    return folder + "/mcl_log" + std::to_string(count) + ".1239e";
}

}  // namespace FBLIB
