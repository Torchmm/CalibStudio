#pragma once
#include "core/Types.hpp"
namespace studio {
bool indexRun(const mono::fs::path &dir, const mono::string &snapshotHash,const mono::string &id,
              const mono::string &digest,const mono::string &state);
std::map<mono::string,mono::string> published(const mono::fs::path &dir,const mono::string &snapshotHash);
void copyIndex(const mono::fs::path &from, const mono::fs::path &to, const mono::string &before,
               const mono::string &after);
void createIndex(const mono::fs::path &dir, const mono::J &snapshot);
mono::J inspect(const mono::fs::path &project);
} // namespace studio
