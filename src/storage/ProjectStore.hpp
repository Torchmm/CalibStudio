#pragma once
#include "core/Types.hpp"

namespace studio {
// Legacy snapshots always keep v1 semantics, including nested history and the A reference.
mono::J archive(const mono::fs::path &project, const mono::fs::path &destination,
                const mono::fs::path &reconnect = {});
mono::J readMono(const mono::fs::path &file);
mono::J createFromSnapshot(const mono::J &data, const mono::fs::path &destination);
mono::J migrate(const mono::fs::path &legacy, const mono::fs::path &destination);
} // namespace studio
