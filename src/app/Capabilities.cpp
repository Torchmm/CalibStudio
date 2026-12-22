#include "Capabilities.hpp"
#include "models/CameraModel.hpp"
#include <ceres/version.h>
#include <Eigen/Core>
#include <openssl/crypto.h>
#include <sqlite3.h>

namespace studio {
mono::J capabilities() {
    using namespace mono;
    J result = {{"schema_version", 2},
                {"version", STUDIO_VERSION},
                {"compiler", STUDIO_COMPILER},
                {"configuration", STUDIO_BUILD},
                {"cmake", STUDIO_CMAKE},
                {"dependencies",
                 {{"OpenCV", cv::getVersionString()},
                  {"Ceres", CERES_VERSION_STRING},
                  {"Eigen", std::to_string(EIGEN_WORLD_VERSION) + "." + std::to_string(EIGEN_MAJOR_VERSION) +
                                "." + std::to_string(EIGEN_MINOR_VERSION)},
                  {"OpenSSL", OpenSSL_version(OPENSSL_VERSION)},
                  {"SQLite", sqlite3_libversion()},
                  {"nlohmann_json", J::meta().at("version").at("string")}}},
                {"models", models},
                {"modules",
                 {{"mono", true},
                  {"rig_prepare", true},
                  {"rig_pair", true},
                  {"rig_graph", true},
                  {"rig_bundle", true},
                  {"rig_check", true},
                  {"rig_export", true},
                  {"channels", true},
                  {"allan", true},
                  {"timecheck", true},
                  {"vi_seed", true},
                  {"vi_solve", true},
                  {"rig_vi_solve", true},
                  {"trajectory_check", true},
                  {"cloud_index", true},
                  {"bridge_read", true},
                  {"rig", false},
                  {"vi", true},
                  {"vi_check", true},
                  {"lc_extract", true},
                  {"lc_solve", true},
                  {"lc_check", true},
                  {"li_seed", true},
                  {"li_deskew", true},
                  {"li_solve", true},
                  {"li_check", true},
                  {"lvi_seed", true},
                  {"lvi_solve", true},
                  {"lvi_project", true},
                  {"lvi_info", true},
                  {"capture", true},
                  {"lvi_check", true},
                  {"ikalibr_exchange", true},
                  {"scene_check", true},
                  {"kalibr_exchange", true},
                  {"lvi", true}}},
                {"external_bridge_probe", "python bridges/bag.py doctor"},
                {"bridges", {{"ros1", false}, {"ros2", false}, {"kalibr", false}, {"ikalibr", false}}}};
#ifdef STUDIO_QT
    result["dependencies"]["Qt"] = STUDIO_QT;
    result["desktop_built"] = true;
#else
    result["desktop_built"] = false;
#endif
    return result;
}
} // namespace studio
