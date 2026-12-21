#pragma once
#include "core/Types.hpp"
#include <opencv2/imgcodecs.hpp>
namespace mono {
string bytes(fs::path);
cv::Mat image(fs::path);
void saveImage(fs::path, const cv::Mat &);
void detect(Request &, Job &, vector<fs::path> paths = {}, bool cache = true, fs::path manifest = {});
bool needsDetection(const Request &);
void redetect(Request &, Job &);
void checkFiles(const Request &, Job &);
void checkGrouping(const Request &);
vector<string> csvRow(string);
} // namespace mono
