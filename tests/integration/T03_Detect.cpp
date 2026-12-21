#include "target/Detect.hpp"
using namespace mono;
TEST(T03, Import) {
    auto dir = fs::u8path("测试" + std::to_string(cv::getTickCount()));
    fs::create_directory(dir);
    cv::Mat im(450, 600, CV_8U, cv::Scalar(180));
    for (int i = 0; i < 7; i++)
        for (int j = 0; j < 10; j++)
            cv::rectangle(im, {50 + j * 50, 50 + i * 50, 50, 50}, cv::Scalar((i + j) % 2 ? 255 : 0), -1);
    auto file = dir / fs::u8path("1棋盘.png");
    saveImage(file, im);
    saveImage(dir / "2.png", im);
    saveImage(dir / "3.png", im.rowRange(0, 430));
    std::ofstream(dir / "4.jpg") << "broken";
    Job job;
    Request r;
    r.root = dir;
    detect(r, job);
    ASSERT_EQ(r.frames.size(), 4);
    EXPECT_EQ(r.frames[0].uv.size(), 54);
    EXPECT_EQ(r.frames[1].reason, "duplicate");
    EXPECT_EQ(r.frames[2].reason, "geometry mismatch");
    EXPECT_EQ(r.frames[3].reason, "decode failed");
    auto old = key(r);
    detect(r, job);
    EXPECT_TRUE(r.frames[0].cached);
    auto q = r;
    q.frames.front().group = "preserve";
    q.frames.front().split = "holdout";
    q.frames[1].enabled = false;
    q.board.cols = 6;
    q.board.rows = 9;
    q.measurement = {500, 350, 100, 100};
    EXPECT_TRUE(needsDetection(q));
    redetect(q, job);
    EXPECT_FALSE(needsDetection(q));
    EXPECT_EQ(q.frames[0].group, "preserve");
    EXPECT_EQ(q.frames[0].split, "holdout");
    EXPECT_FALSE(q.frames[1].enabled);
    EXPECT_EQ(q.measurement, cv::Rect(500, 350, 100, 100));
    saveImage(file, im.rowRange(0, 430));
    redetect(q, job);
    ASSERT_EQ(q.h, 430);
    EXPECT_TRUE(q.measurement.empty());
    saveImage(file, im);
    r.board.cols = 8;
    r.board.rows = 5;
    detect(r, job);
    EXPECT_FALSE(r.frames[0].active());
    r.board = {};
    im.setTo(0);
    saveImage(file, im);
    detect(r, job);
    EXPECT_NE(old, key(r));
    EXPECT_FALSE(r.frames[0].active());
    fs::remove_all(dir);
}
