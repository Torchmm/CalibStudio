#include "Types.hpp"
#include <openssl/sha.h>
namespace mono {
string digest(const string &s) {
    unsigned char b[32];
    SHA256((const unsigned char *)s.data(), s.size(), b);
    std::ostringstream o;
    for (auto i : b)
        o << std::hex << std::setw(2) << std::setfill('0') << int(i);
    return o.str();
}
string key(const Request &r) {
    J j = {r.board.cols, r.board.rows, r.board.step, r.w, r.h, r.options};
    for (auto &f : r.frames) {
        j.push_back(
            {f.id, f.hash, f.enabled, f.reason, f.method, f.orientation, f.group, f.split, f.excluded});
        for (auto p : f.uv)
            j.push_back({p.x, p.y});
    }
    return digest(j.dump());
}
} // namespace mono
