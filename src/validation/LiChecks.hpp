#pragma once
#include "li/Deskewer.hpp"
#include "streams/CsvReader.hpp"
namespace studio::li {
J review(const vector<Scan> &, const Sweeps &, const vector<Link> &fit, const vector<Link> &held,
         const std::set<int> &, const ImuChannel &, Ns delta);
J checks(const J &result, const J &other = {});
} // namespace studio::li
