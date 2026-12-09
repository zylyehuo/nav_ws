#include "map_bundle.hpp"

#include <boost/filesystem.hpp>
#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace fastlio {
namespace {
namespace fs = boost::filesystem;
using nlohmann::json;
constexpr uint64_t max_id = std::numeric_limits<uint32_t>::max();

class CatalogLock {
public:
    explicit CatalogLock(const fs::path &path) {
        fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0666);
        if (fd_ < 0) throw std::runtime_error("Cannot open map catalog lock: " + std::string(std::strerror(errno)));
        if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
            ::close(fd_);
            throw std::runtime_error("Map catalog is busy; retry saving after the other save finishes");
        }
    }
    ~CatalogLock() { ::flock(fd_, LOCK_UN); ::close(fd_); }
    CatalogLock(const CatalogLock &) = delete;
    CatalogLock &operator=(const CatalogLock &) = delete;
private:
    int fd_;
};

uint64_t positive_id(const json &value) {
    if (!value.is_number_unsigned() || value.get<uint64_t>() == 0 || value.get<uint64_t>() > max_id)
        throw std::runtime_error("Invalid map ID in maps.json");
    return value.get<uint64_t>();
}

json read_catalog(const fs::path &root) {
    const auto path = root / "maps.json";
    if (!fs::exists(path)) return {{"version", 1}, {"next_id", 1u}, {"maps", json::array()}};
    std::ifstream in(path.string());
    if (!in) throw std::runtime_error("Cannot read map catalog: " + path.string());
    // Parse the entire file, so a truncated/concatenated catalog is never reset.
    std::ostringstream content;
    content << in.rdbuf();
    const auto catalog = json::parse(content.str());
    if (catalog.at("version") != 1 || !catalog.at("maps").is_array() ||
        !catalog.at("next_id").is_number_unsigned())
        throw std::runtime_error("Invalid maps.json schema");
    std::set<uint64_t> ids;
    std::set<std::string> names;
    uint64_t highest = 0;
    for (const auto &entry : catalog.at("maps")) {
        const auto id = positive_id(entry.at("map_id"));
        const auto name = entry.at("map_name").get<std::string>();
        const fs::path pcd(entry.at("map_3d").get<std::string>());
        if (name.empty() || name == "." || name == ".." || fs::path(name).filename().string() != name ||
            pcd.parent_path().string() != name || pcd.filename().empty() ||
            pcd.extension() != ".pcd" || !ids.insert(id).second || !names.insert(name).second)
            throw std::runtime_error("Invalid or duplicate map entry in maps.json");
        highest = std::max(highest, id);
    }
    const auto next = catalog.at("next_id").get<uint64_t>();
    if (next <= highest || next > max_id + 1)
        throw std::runtime_error("Invalid next_id in maps.json");
    return catalog;
}

// A process may have stopped after publishing a directory but before updating
// the catalog. Preserve that directory and never reuse its numeric ID.
uint64_t next_available_id(const fs::path &root, uint64_t next) {
    for (const auto &entry : fs::directory_iterator(root)) {
        const auto name = entry.path().filename().string();
        if (name.compare(0, 4, "map_") != 0) continue;
        const auto end = name.find('_', 4);
        if (end == std::string::npos || end == 4) continue;
        const auto number = name.substr(4, end - 4);
        if (number.find_first_not_of("0123456789") != std::string::npos) continue;
        try {
            const auto id = std::stoull(number);
            if (id <= max_id) next = std::max(next, static_cast<uint64_t>(id + 1));
        } catch (const std::exception &) { /* Unrelated filenames are ignored. */ }
    }
    if (next > max_id) throw std::runtime_error("No map IDs remain");
    return next;
}

void write_json(const fs::path &path, const json &data) {
    std::ofstream out(path.string());
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << data.dump(2) << '\n';
    out.close();
}
}  // namespace

nlohmann::json save_map_bundle(const std::string &directory, const std::string &pcd_name,
                              bool has_2d, const std::function<void(const std::string &)> &writer,
                              uint32_t update_map_id) {
    if (directory.empty() || pcd_name.empty() || fs::path(pcd_name).filename().string() != pcd_name ||
        fs::path(pcd_name).extension() != ".pcd")
        throw std::runtime_error("Map bundle requires a directory and a .pcd filename");
    const auto root = fs::absolute(directory);
    fs::create_directories(root);
    CatalogLock lock(root / ".maps.lock");
    auto catalog = read_catalog(root);
    std::size_t entry_index = catalog.at("maps").size();
    uint64_t revision = 1;
    if (update_map_id) {
        for (std::size_t i = 0; i < catalog.at("maps").size(); ++i)
            if (catalog["maps"][i].at("map_id").get<uint64_t>() == update_map_id) entry_index = i;
        if (entry_index == catalog.at("maps").size())
            throw std::runtime_error("Cannot update an unregistered map ID: " + std::to_string(update_map_id));
        revision = positive_id(catalog["maps"][entry_index].value("revision", json(1u))) + 1;
    }
    const auto id = update_map_id ? update_map_id :
        next_available_id(root, catalog.at("next_id").get<uint64_t>());
    const auto now = std::time(nullptr);
    std::tm local{};
    if (!localtime_r(&now, &local)) throw std::runtime_error("Cannot determine map save time");
    std::ostringstream name, timestamp;
    name << "map_" << std::setw(6) << std::setfill('0') << id << '_' << std::put_time(&local, "%Y%m%d_%H%M%S");
    timestamp << std::put_time(&local, "%Y-%m-%dT%H:%M:%S%z");
    auto map_name = name.str();
    if (update_map_id) {
        do {
            if (revision > max_id) throw std::runtime_error("No map revisions remain");
            map_name = name.str() + "_v" + std::to_string(revision++);
        } while (fs::exists(root / map_name));
        --revision;
    }
    const auto final = root / map_name;
    if (fs::exists(final)) throw std::runtime_error("Map directory already exists: " + final.string());
    auto pattern = (root / ".pending-map-XXXXXX").string();
    std::vector<char> buffer(pattern.begin(), pattern.end());
    buffer.push_back('\0');
    if (!::mkdtemp(buffer.data())) throw std::runtime_error("Cannot create map staging directory");
    fs::path pending(buffer.data());
    const auto prefix = fs::path(pcd_name).stem().string() + "_2d";
    json entry = {{"map_id", id}, {"map_name", map_name}, {"created_at", timestamp.str()},
                  {"revision", revision},
                  {"directory", map_name}, {"map_3d", map_name + '/' + pcd_name},
                  {"map_3d_config", map_name + '/' + pcd_name + ".yaml"},
                  {"config", map_name + "/mapping_config.yaml"}};
    if (update_map_id) {
        entry["created_at"] = catalog["maps"][entry_index].at("created_at");
        entry["updated_at"] = timestamp.str();
    }
    std::vector<std::string> required{pcd_name, pcd_name + ".yaml", "mapping_config.yaml"};
    if (has_2d) {
        entry["map_2d"] = map_name + '/' + prefix + ".pgm";
        entry["map_2d_config"] = map_name + '/' + prefix + ".yaml";
        entry["map_2d_state"] = map_name + '/' + prefix + ".state";
        for (const auto *suffix : {".pgm", ".yaml", ".state"}) required.push_back(prefix + suffix);
    }
    try {
        writer((pending / pcd_name).string());
        for (const auto &file : required) {
            if (!fs::is_regular_file(pending / file) || fs::file_size(pending / file) == 0)
                throw std::runtime_error("Map bundle is incomplete: " + file);
        }
        write_json(pending / "map_info.json", entry);
        if (update_map_id) {
            catalog["maps"][entry_index] = entry;
        } else {
            catalog["maps"].push_back(entry);
            catalog["next_id"] = id + 1;
        }
        write_json(pending / ".maps.json.tmp", catalog);
        // Both renames stay on one filesystem. Readers see complete directories
        // and either the previous or new catalog, never partially written JSON.
        fs::rename(pending, final);
        pending = final;
        fs::rename(final / ".maps.json.tmp", root / "maps.json");
    } catch (...) {
        boost::system::error_code ignored;
        fs::remove_all(pending, ignored);
        throw;
    }
    return entry;
}

nlohmann::json identify_map_bundle(const std::string &pcd_path) {
    const auto pcd = fs::canonical(pcd_path);
    const auto root = pcd.parent_path().parent_path();
    const auto info_path = pcd.parent_path() / "map_info.json";
    if (!fs::exists(root / "maps.json")) {
        if (fs::exists(info_path))
            throw std::runtime_error("Map bundle has no maps.json; restore its catalog before updating");
        return json::object();
    }
    const auto catalog = read_catalog(root);
    for (const auto &entry : catalog.at("maps")) {
        if (fs::weakly_canonical(root / entry.at("map_3d").get<std::string>()) == pcd)
            return {{"map_id", entry.at("map_id")}, {"map_root", root.string()}};
    }
    // Historical snapshots keep their original map_info.json. Check that its
    // path identifies this exact PCD and that its ID still belongs to this root.
    if (fs::exists(info_path)) {
        std::ifstream in(info_path.string());
        const auto info = json::parse(in);
        const auto id = positive_id(info.at("map_id"));
        const fs::path relative(info.at("map_3d").get<std::string>());
        if (relative.is_absolute() || relative.parent_path() != pcd.parent_path().filename() ||
            relative.filename() != pcd.filename())
            throw std::runtime_error("Map snapshot metadata does not match its PCD path");
        for (const auto &entry : catalog.at("maps"))
            if (entry.at("map_id").get<uint64_t>() == id)
                return {{"map_id", id}, {"map_root", root.string()}};
        throw std::runtime_error("Map snapshot ID is absent from maps.json");
    }
    return json::object();
}

std::string latest_bundle_map(const std::string &directory) {
    const auto root = fs::absolute(directory);
    const auto catalog = read_catalog(root);
    const json *latest = nullptr;
    for (const auto &entry : catalog.at("maps"))
        if (!latest || entry.at("map_id").get<uint64_t>() > latest->at("map_id").get<uint64_t>()) latest = &entry;
    if (!latest) return {};
    const auto path = root / latest->at("map_3d").get<std::string>();
    if (!fs::is_regular_file(path)) throw std::runtime_error("Latest map is missing: " + path.string());
    return path.string();
}

std::string bundle_map_by_id(const std::string &directory, uint32_t map_id) {
    if (map_id == 0) throw std::runtime_error("Explicit map lookup requires a nonzero map ID");
    const auto root = fs::absolute(directory);
    const auto catalog = read_catalog(root);
    for (const auto &entry : catalog.at("maps")) {
        if (entry.at("map_id").get<uint64_t>() != map_id) continue;
        const auto path = root / entry.at("map_3d").get<std::string>();
        if (!fs::is_regular_file(path))
            throw std::runtime_error("Map ID " + std::to_string(map_id) + " PCD is missing: " + path.string());
        return path.string();
    }
    throw std::runtime_error("Map ID " + std::to_string(map_id) + " is absent from " + (root / "maps.json").string());
}
}  // namespace fastlio
