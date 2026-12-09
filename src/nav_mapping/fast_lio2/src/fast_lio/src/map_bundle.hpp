#pragma once

#include <functional>
#include <cstdint>
#include <string>
#include <nlohmann/json.hpp>

namespace fastlio {

// The writer receives a private staging PCD path. Only complete bundles enter
// maps.json. Returned paths are relative to the catalog directory. A nonzero
// update_map_id replaces that catalog entry with a new snapshot of the same ID;
// the previous snapshot directory is retained.
nlohmann::json save_map_bundle(const std::string &directory, const std::string &pcd_name,
                              bool has_2d, const std::function<void(const std::string &)> &writer,
                              uint32_t update_map_id = 0);

// Resolve a current or historical bundle PCD to its owning catalog and ID.
// Legacy PCDs without an index return an empty object.
nlohmann::json identify_map_bundle(const std::string &pcd_path);

// Empty when there is no catalog yet; malformed catalogs and missing maps fail.
std::string latest_bundle_map(const std::string &directory);

// Resolve an explicit nonzero map ID to its current snapshot. Unknown IDs,
// malformed catalogs and missing PCDs fail instead of selecting another map.
std::string bundle_map_by_id(const std::string &directory, uint32_t map_id);

}  // namespace fastlio
