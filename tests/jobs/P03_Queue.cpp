#include <gtest/gtest.h>
#include "jobs/RunQueue.hpp"
#include "app/CalibrationService.hpp"
using namespace mono;
using namespace studio;
using namespace std::chrono_literals;

TEST(P03, FrozenInputAndLateCompletion) {
    RunQueue queue(2);
    Request r;
    r.options["seed"] = 42;
    std::promise<void> started, release;
    auto unblock = release.get_future().share();
    auto a = queue.submit({r, {}}, [&](Request &in, RunSet &out, Job &job) {
        started.set_value();
        unblock.wait_for(5s);
        job.check("late");
        out.id = in.options.at("seed").dump();
    });
    EXPECT_EQ(started.get_future().wait_for(5s), std::future_status::ready);
    r.options["seed"] = 123;
    auto b = queue.submit({r, {}}, [](Request &in, RunSet &out, Job &job) {
        job.check("ready");
        out.id = in.options.at("seed").dump();
    });
    r.options["seed"] = 999;
    EXPECT_EQ(b.done.wait_for(5s), std::future_status::ready);
    release.set_value();
    ASSERT_EQ(b.done.get().state, Phase::Succeeded);
    ASSERT_EQ(a.done.get().state, Phase::Succeeded);
    EXPECT_EQ(b.done.get().snapshot->results.id, "123");
    EXPECT_EQ(a.done.get().snapshot->results.id, "42");
    EXPECT_FALSE(queue.current(a.id));
    EXPECT_TRUE(queue.current(b.id));
    EXPECT_EQ(b.status().stage, "ready");
    EXPECT_NE(a.id, b.id);
}

TEST(P03, BoundQueuedCancellationAndRetry) {
    RunQueue queue(1);
    std::promise<void> entered, release;
    auto unblock = release.get_future().share();
    auto a = queue.submit({}, [&](Request &, RunSet &, Job &job) {
        entered.set_value();
        unblock.wait_for(5s);
        job.check("should cancel");
    });
    EXPECT_EQ(entered.get_future().wait_for(5s), std::future_status::ready);
    std::atomic<int> calls{0};
    auto b = queue.submit({}, [&](Request &, RunSet &, Job &) { ++calls; });
    EXPECT_EQ(b.status().phase, Phase::Queued);
    b.cancel();
    a.cancel();
    release.set_value();
    EXPECT_EQ(a.done.get().state, Phase::Cancelled);
    EXPECT_EQ(b.done.get().state, Phase::Cancelled);
    EXPECT_EQ(calls, 0);
    auto c = queue.retry(b);
    EXPECT_NE(c.id, b.id);
    EXPECT_EQ(c.done.get().state, Phase::Succeeded);
    EXPECT_EQ(calls, 1);
}

TEST(P03, FailedAttemptPreservesPreviousResult) {
    RunQueue queue(1);
    RunSet prior;
    prior.id = "preserved";
    auto failed = queue.submit({{}, prior}, [](Request &, RunSet &out, Job &job) {
        job.check("input");
        out.id = "bad";
        throw std::invalid_argument("missing exposure");
    });
    auto result = failed.done.get();
    EXPECT_EQ(result.state, Phase::Failed);
    EXPECT_EQ(result.error.at("stage"), "input");
    EXPECT_EQ(result.error.at("reason"), "missing exposure");
    EXPECT_EQ(prior.id, "preserved");
    EXPECT_FALSE(result.snapshot);
    EXPECT_THROW(RunQueue(0), std::invalid_argument);
    EXPECT_THROW(inspectMono({}, models), std::invalid_argument);
}
