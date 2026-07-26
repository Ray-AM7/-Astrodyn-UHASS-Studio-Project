#pragma once

#include "meridian/state.hpp"
#include <string>
#include <vector>

namespace meridian {

void write_samples_csv(const std::string& path, const std::vector<SampleRow>& rows);
void ensure_parent_dir(const std::string& path);

} // namespace meridian
