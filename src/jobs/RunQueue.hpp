#pragma once
#include "core/CalibrationService.hpp"
#include <condition_variable>
#include <deque>
#include <future>
#include <mutex>
#include <thread>

namespace studio {
using JobId = std::uint64_t;
struct Snapshot {
    mono::Request input;
    mono::RunSet results;
};
enum class Phase { Queued, Running, Succeeded, Failed, Cancelled };
struct Status {
    Phase phase = Phase::Queued;
    std::string stage = "queued";
};
struct Outcome {
    Phase state;
    std::shared_ptr<const Snapshot> snapshot;
    mono::J error;
};
using Operation = std::function<void(mono::Request &, mono::RunSet &, mono::Job &)>;
using Progress = std::function<void(JobId, const std::string &)>;
using Finished = std::function<void(JobId, const Outcome &)>;
struct Work;
struct Ticket {
    JobId id = 0;
    std::shared_future<Outcome> done;
    void cancel() const;
    Status status() const;

  private:
    friend class RunQueue;
    std::shared_ptr<Work> work;
};

// A queue belongs to one consumer. Each submission replaces the active display ID,
// but completed tickets retain their own immutable result.
class RunQueue {
  public:
    explicit RunQueue(size_t parallelism = 1);
    ~RunQueue();
    RunQueue(const RunQueue &) = delete;
    RunQueue &operator=(const RunQueue &) = delete;
    Ticket submit(Snapshot, Operation, Progress = {}, Finished = {});
    Ticket retry(const Ticket &, Progress = {}, Finished = {});
    bool current(JobId id) const { return id != 0 && latest.load() == id; }
    void shutdown();

  private:
    void worker();
    std::atomic<JobId> latest{0};
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<std::shared_ptr<Work>> pending;
    std::map<JobId, std::shared_ptr<Work>> running;
    std::vector<std::thread> workers;
    bool stopping = false;
};
} // namespace studio
