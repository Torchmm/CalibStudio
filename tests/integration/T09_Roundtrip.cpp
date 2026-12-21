#include "../Samples.hpp"
#include "core/CalibrationService.hpp"
TEST(T09, MeasurementRegionIsDiagnosticOnly) {
    Request r, restored;
    RunSet s, empty;
    r.w = 100;
    r.h = 60;
    r.root = fs::current_path();
    s.fingerprint = key(r);
    auto project = projectData(r, s, r.root);
    project["measurement_roi"] = {10, 5, 20, 15};
    ASSERT_TRUE(restore(project, restored, empty, r.root));
    EXPECT_EQ(projectData(restored, empty, r.root)["measurement_roi"], J({10, 5, 20, 15}));
    for (auto bad : {J({10, 5, 91, 15}), J({10, -1, 20, 15}), J({0, 0, 0, 4}), J({1.5, 2, 3, 4}),
                     J({1, 2, 3}), J({1, 1, 4294967298LL, 3})}) {
        project["measurement_roi"] = bad;
        EXPECT_THROW(restore(project, restored, empty, r.root), std::invalid_argument);
    }
}
TEST(T09, RegionOnlyReportsOpenedSplits) {
    auto r = samples(2);
    r.root = fs::current_path();
    Job job;
    auto set = calibrate(r, {"double_sphere"}, "", job, "synthetic_test");
    auto out = fs::path("region-" + std::to_string(cv::getTickCount()));
    publish(set, r, out / "baseline", job);
    auto baseline = J::parse(bytes(out / "baseline/double_sphere/result.json"));
    EXPECT_FALSE(baseline.at("quality").contains("measurement_roi"));
    r.measurement = {0, 0, r.w, r.h};
    EXPECT_EQ(key(r), set.fingerprint);
    publish(set, r, out / "selected", job);
    auto dir = out / "selected/double_sphere";
    auto result = J::parse(bytes(dir / "result.json"));
    EXPECT_EQ(result.at("parameters"), baseline.at("parameters"));
    EXPECT_EQ(result.at("status"), baseline.at("status"));
    auto quality = J::parse(bytes(dir / "quality.json"));
    EXPECT_EQ(quality, result.at("quality"));
    EXPECT_NE(bytes(dir / "report.html").find("测量区"), string::npos);
    EXPECT_NE(bytes(dir / "report.html").find("内参不确定度"), string::npos);
    EXPECT_TRUE(quality.at("uncertainty").is_object());
    EXPECT_EQ(quality.at("uncertainty"), set.runs.at("double_sphere").log["uncertainty"]);
    fs::remove_all(out);
    ASSERT_TRUE(quality.contains("measurement_roi"));
    auto roi = quality.at("measurement_roi");
    EXPECT_EQ(roi.at("xywh"), J({0, 0, 1280, 800}));
    EXPECT_EQ(roi.at("fit").at("points"), 1188);
    EXPECT_EQ(roi.at("fit").at("rms_px"), baseline.at("fit").at("rms_px"));
    EXPECT_FALSE(roi.contains("holdout"));
}
TEST(T09, Roundtrip) {
    for (int i = 0; i < 4; i++) {
        auto k = truth(i);
        J j = {{"model", models[i]},
               {"parameters", k.params()},
               {"source", "manual"},
               {"image_size", {1280, 800}},
               {"schema_version", 1}};
        auto a = loadCamera(J::parse(j.dump()));
        EXPECT_EQ(k.params(), a.params());
        EXPECT_EQ(j["source"], "manual");
        j["parameters"].erase("fx");
        EXPECT_THROW(loadCamera(j), std::exception);
        j["model"] = "invalid";
        EXPECT_THROW(loadCamera(j), std::exception);
    }
    auto r = samples(2);
    Job job;
    auto set = calibrate(r, {"double_sphere"}, "", job, "synthetic_test");
    auto dir = fs::u8path("中文" + std::to_string(cv::getTickCount()));
    r.frames[0].enabled = false;
    EXPECT_THROW(publish(set, r, dir, job), std::exception);
    r.frames[0].enabled = true;
    job.cancel = true;
    EXPECT_THROW(publish(set, r, dir, job), Cancelled);
    EXPECT_FALSE(fs::exists(dir));
    job.cancel = false;
    publish(set, r, dir, job);
    EXPECT_THROW(publish(set, r, dir, job), std::exception);
    auto k = loadCamera(J::parse(bytes(dir / "double_sphere/result.json")));
    EXPECT_EQ(k.params(), set.runs.at("double_sphere").seed.k.params());
    r.root = fs::current_path();
    Request rr;
    RunSet ss;
    auto j = projectData(r, set, r.root);
    for (auto &f : j["frames"])
        f[2] = digest("");
    // Missing or changed files invalidate project results.
    EXPECT_FALSE(restore(j, rr, ss, r.root));
    EXPECT_EQ(ss.runs.at("double_sphere").seed.k.params(), k.params());
    fs::remove_all(dir);
}

TEST(T09, RejectStaleOrAlteredSnapshots) {
    auto r = samples(3);
    Job job;
    r.root = fs::current_path();
    auto set = calibrate(r, {"eucm"}, "", job, "synthetic_test");
    auto j = projectData(r, set, r.root);
    Request rr;
    RunSet ss;
    j["runs"]["eucm"]["doc"]["parameters"]["fx"] = 600;
    EXPECT_THROW(restore(j, rr, ss, r.root), std::exception);
    auto &run = set.runs.at("eucm");
    run.doc["parameters"]["fy"] = 77;
    EXPECT_FALSE(run.ok());
}
TEST(T09, RejectInvalidInputs) {
    auto r = samples(3);
    Job j;
    r.frames[0].uv.pop_back();
    EXPECT_THROW(training(r), std::exception);
    r = samples(3);
    r.frames.back().id = r.frames.front().id;
    EXPECT_THROW(calibrate(r, {"eucm"}, "", j), std::exception);
    r = samples(3);
    r.frames.back().hash = r.frames.front().hash = "same pixels";
    EXPECT_THROW(calibrate(r, {"eucm"}, "", j), std::exception);
    r = samples(3);
    r.frames.front().orientation = 6;
    r.frames.back().orientation = 1;
    EXPECT_THROW(calibrate(r, {"eucm"}, "", j), std::exception);
}
TEST(T09, FinalChecksSourcesAndEmptyHoldout) {
    auto r = samples(2);
    Job j;
    for (auto &f : r.frames)
        if (f.split == "holdout")
            f.enabled = false;
    auto set = calibrate(r, {"double_sphere"}, "double_sphere", j, "synthetic_test");
    EXPECT_TRUE(set.finalModel.empty());
    auto q = samples(3);
    q.frames.back().hash = "old hash";
    q.frames.back().path = "changed.png";
    auto candidate = calibrate(q, {"eucm"}, "", j, "synthetic_test");
    EXPECT_THROW(validateFinal(candidate, q, "eucm", j), std::exception);
    EXPECT_TRUE(candidate.finalModel.empty());
}
TEST(T09, FitDiagnostics) {
    auto r = samples(0, true);
    Job j;
    r.frames[0].uv[2].x += 25;
    auto set = calibrate(r, {"pinhole_radtan"}, "", j, "synthetic_test");
    auto &run = set.runs.at("pinhole_radtan");
    ASSERT_TRUE(run.ok());
    auto quality = run.doc.at("quality");
    ASSERT_TRUE(quality.contains("rank"));
    EXPECT_EQ(quality["rank"]["intrinsic_rank"], 9);
    EXPECT_EQ(quality["rank"]["free"], 9);
    auto marks = quality["outliers"]["points"];
    EXPECT_TRUE(std::any_of(marks.begin(), marks.end(),
                            [](const J &p) { return p.at("frame_id") == "0" && p.at("corner_id") == 2; }));
    EXPECT_EQ(run.doc["fit"]["points"], 1188);
    EXPECT_EQ(run.doc["holdout"]["points"], 0);
}

#ifdef _WIN32
#include "io/PublishDirectory.hpp"
#include <future>
TEST(T09, PublishAfterReaderReleasesTemporaryOutput) {
    auto dir = fs::u8path("占用" + std::to_string(cv::getTickCount()));
    auto tmp = dir;
    tmp += ".tmp";
    ASSERT_TRUE(fs::create_directory(tmp));
    writeFile(tmp / "run.json", "original");
    std::ifstream reader(tmp / "run.json");
    ASSERT_TRUE(reader);
    std::error_code ec;
    fs::rename(tmp, dir, ec);
    ASSERT_EQ(ec.value(), 5);
    Job job;
    auto release = std::async(std::launch::async, [&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        reader.close();
    });
    publishDirectory(tmp, dir, job);
    release.get();
    EXPECT_EQ(bytes(dir / "run.json"), "original");
    EXPECT_THROW(publishDirectory(tmp, dir, job), std::runtime_error);
    fs::remove_all(dir);
}
#endif
