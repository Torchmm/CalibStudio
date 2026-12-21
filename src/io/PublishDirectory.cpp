#include "PublishDirectory.hpp"
#ifdef _WIN32
#include <Windows.h>
#include <thread>
#include <chrono>
#endif
namespace mono {
void publishDirectory(const fs::path &tmp, const fs::path &out, Job &job) {
    for (int attempt = 0;; ++attempt) {
        job.check();
        if (fs::exists(out))
            throw std::runtime_error("output already exists");
#ifdef _WIN32
        // A reader holding a child without FILE_SHARE_DELETE can temporarily prevent a directory rename.
        // MoveFileW never replaces a destination that appeared between our check and the move.
        if (MoveFileW(tmp.c_str(), out.c_str()))
            return;
        auto error = GetLastError();
        if ((error != ERROR_ACCESS_DENIED && error != ERROR_SHARING_VIOLATION) || attempt >= 7)
            throw fs::filesystem_error("publish directory", tmp, out,
                                       std::error_code(error, std::system_category()));
        std::this_thread::sleep_for(std::chrono::milliseconds(10 << std::min(attempt, 4)));
#else
        fs::rename(tmp, out);
        return;
#endif
    }
}
} // namespace mono
