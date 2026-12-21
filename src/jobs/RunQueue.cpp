#include "RunQueue.hpp"
namespace studio {
using namespace mono;
struct Work {
    const Snapshot frozen;
    const Operation operation;
    Progress progress;
    Finished finished;
    Job token;
    JobId id = 0;
    std::promise<Outcome> promise;
    std::mutex mutex;
    Status status;
    Work(Snapshot s, Operation op, Progress p, Finished f)
        : frozen(std::move(s)), operation(std::move(op)), progress(std::move(p)), finished(std::move(f)) {}
    Outcome execute() {
        token.progress = [this](string stage) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                status.stage = stage;
            }
            if (progress)
                progress(id, stage);
        };
        {
            std::lock_guard<std::mutex> lock(mutex);
            status = {Phase::Running, "running"};
        }
        auto failure = [&](string code, string reason) -> Outcome {
            return {Phase::Failed,
                    nullptr,
                    {{"code", code}, {"reason", reason}, {"stage", status.stage}, {"job_id", id}}};
        };
        try {
            token.check();
            auto data = std::make_shared<Snapshot>(frozen);
            auto run = operation;
            run(data->input, data->results, token);
            token.check();
            return {Phase::Succeeded, data, {}};
        } catch (const Cancelled &) {
            return {Phase::Cancelled, nullptr, {}};
        } catch (const std::invalid_argument &e) {
            return failure("invalid_input", e.what());
        } catch (const std::exception &e) {
            return failure("operation_failed", e.what());
        } catch (...) {
            return failure("internal_error", "unknown exception");
        }
    }
};
void Ticket::cancel() const {
    if (work)
        work->token.cancel = true;
}
Status Ticket::status() const {
    if (!work)
        throw std::logic_error("empty job ticket");
    std::lock_guard<std::mutex> lock(work->mutex);
    return work->status;
}
RunQueue::RunQueue(size_t n) {
    if (!n || n > 64)
        throw std::invalid_argument("parallelism outside 1..64");
    try {
        for (size_t i = 0; i < n; ++i)
            workers.emplace_back([this] { worker(); });
    } catch (...) {
        shutdown();
        throw;
    }
}
RunQueue::~RunQueue() {
    shutdown();
}
void RunQueue::shutdown() {
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (stopping)
            return;
        stopping = true;
        for (auto &w : pending)
            w->token.cancel = true;
        for (auto &entry : running)
            entry.second->token.cancel = true;
    }
    ready.notify_all();
    for (auto &thread : workers)
        thread.join();
}
Ticket RunQueue::submit(Snapshot snapshot, Operation operation, Progress progress, Finished finished) {
    if (!operation)
        throw std::invalid_argument("empty job");
    auto w = std::make_shared<Work>(std::move(snapshot), std::move(operation), std::move(progress),
                                    std::move(finished));
    Ticket ticket;
    ticket.work = w;
    ticket.done = w->promise.get_future().share();
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (stopping)
            throw std::logic_error("queue stopped");
        pending.push_back(w);
        ticket.id = w->id = ++latest;
    }
    ready.notify_one();
    return ticket;
}
Ticket RunQueue::retry(const Ticket &t, Progress p, Finished f) {
    if (!t.work || t.done.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        throw std::logic_error("job has not completed");
    return submit(t.work->frozen, t.work->operation, std::move(p), std::move(f));
}
void RunQueue::worker() {
    for (;;) {
        std::shared_ptr<Work> w;
        {
            std::unique_lock<std::mutex> lock(mutex);
            ready.wait(lock, [&] { return stopping || !pending.empty(); });
            if (pending.empty())
                return;
            w = pending.front();
            pending.pop_front();
            running.emplace(w->id, w);
        }
        auto out = w->execute();
        {
            std::lock_guard<std::mutex> lock(w->mutex);
            w->status.phase = out.state;
        }
        w->promise.set_value(out);
        try {
            if (w->finished)
                w->finished(w->id, out);
        } catch (...) {
            // A failed UI notification must not terminate the worker or change the ticket.
        }
        std::lock_guard<std::mutex> lock(mutex);
        running.erase(w->id);
    }
}
} // namespace studio
