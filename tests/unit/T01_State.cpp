#include <gtest/gtest.h>
#include "core/Types.hpp"
using namespace mono;
TEST(T01, State) {
    Request original;
    original.frames.emplace_back();
    auto disabledFrame = original, zoomOnly = original;
    disabledFrame.frames[0].enabled = false;
    zoomOnly.zoom = 2;
    EXPECT_NE(key(original), key(disabledFrame));
    EXPECT_EQ(key(original), key(zoomOnly));
    Job job;
    EXPECT_FALSE(job.cancel);
    job.cancel = true;
    EXPECT_THROW(job.check(), Cancelled);
}
