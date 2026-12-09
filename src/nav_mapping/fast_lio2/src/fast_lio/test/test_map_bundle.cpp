#include "map_bundle.hpp"
#include "parameter_snapshot.hpp"
#include "resume_support.hpp"
#include "occupancy_grid_2d.hpp"
#include <boost/filesystem.hpp>
#include <gtest/gtest.h>
#include <fstream>
#include <cstdlib>
#include <yaml-cpp/yaml.h>
#include <rclcpp/parameter_map.hpp>

namespace {
namespace fs = boost::filesystem;
using nlohmann::json;

class MapBundle : public ::testing::Test {
protected:
    fs::path root;
    fastlio::MapArchive archive{0.2};
    fastlio::MapMetadata metadata;
    fastlio::OccupancyGrid2D grid{fastlio::Grid2DConfig{}};
    void SetUp() override {
        char pattern[] = "/tmp/fastlio_bundle_test_XXXXXX";
        const auto path = ::mkdtemp(pattern);
        ASSERT_NE(path, nullptr);
        root = path;
        for (int x = 0; x < 15; ++x) for (int y = 0; y < 15; ++y)
            archive.add(0.3f*x, 0.3f*y, 0, 1);
        fastlio::OccupancyGrid2D::Input cloud;
        pcl::PointXYZINormal point{};
        point.x = 3; point.y = 0; point.z = 0;
        cloud.push_back(point);
        fastlio::OccupancyGrid2D::Cloud slice, flat;
        ASSERT_TRUE(grid.insert(cloud, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                                {0, 0, -9.809}, slice, flat));
    }
    void TearDown() override { fs::remove_all(root); }
    json read(const fs::path &path) {
        std::ifstream in(path.string());
        return json::parse(in);
    }
    std::string bytes(const fs::path &path) {
        std::ifstream in(path.string(), std::ios::binary);
        return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    }
    void write_map(const std::string &pcd, bool has_2d = true) {
        archive.save(pcd, metadata);
        if (has_2d) grid.save(pcd, YAML::LoadFile(pcd + ".yaml")["pcd_fingerprint"].as<std::string>());
        fastlio::save_parameter_snapshot((fs::path(pcd).parent_path() / "mapping_config.yaml").string(), {
            rclcpp::Parameter("mapping_2d.enabled", has_2d),
            rclcpp::Parameter("max_iteration", 3),
            rclcpp::Parameter("filter_size_map", 0.2),
            rclcpp::Parameter("mapping.extrinsic_T", std::vector<double>{0, 0, -0.15}),
            rclcpp::Parameter("common.lid_topic", std::string("/points"))});
    }
    json save(bool has_2d = true, uint32_t update_id = 0) {
        return fastlio::save_map_bundle(root.string(), "output.pcd", has_2d,
            [this, has_2d](const std::string &pcd) { write_map(pcd, has_2d); }, update_id);
    }
    void no_pending() {
        for (const auto &entry : fs::directory_iterator(root))
            EXPECT_NE(entry.path().filename().string().find(".pending-map-"), 0u);
    }
};

TEST_F(MapBundle, SavesCompleteMapsAppendsIdsAndPreservesHistory) {
    const auto first = save();
    const auto pcd = root / first.at("map_3d").get<std::string>();
    const auto original = bytes(pcd);
    EXPECT_EQ(first.at("map_id"), 1);
    EXPECT_EQ(first.at("map_name").get<std::string>().find("map_000001_"), 0u);
    for (const auto *key : {"map_3d", "map_3d_config", "map_2d", "map_2d_config", "map_2d_state", "config"})
        EXPECT_TRUE(fs::is_regular_file(root / first.at(key).get<std::string>()));
    EXPECT_EQ(read(root / first.at("directory").get<std::string>() / "map_info.json"), first);
    archive.add(10, 10, 0, 2);
    const auto second = save();
    EXPECT_EQ(second.at("map_id"), 2);
    EXPECT_NE(first.at("map_name"), second.at("map_name"));
    EXPECT_EQ(bytes(pcd), original);
    const auto catalog = read(root / "maps.json");
    EXPECT_EQ(catalog.at("next_id"), 3);
    ASSERT_EQ(catalog.at("maps").size(), 2u);
    EXPECT_EQ(catalog.at("maps")[0], first);
    EXPECT_EQ(catalog.at("maps")[1], second);
    EXPECT_EQ(fastlio::latest_bundle_map(root.string()), (root / second.at("map_3d").get<std::string>()).string());
    no_pending();
}

TEST_F(MapBundle, BundleCanRestoreBothMapsAndContainsTypedParameters) {
    const auto saved = save();
    const auto pcd = (root / saved.at("map_3d").get<std::string>()).string();
    fastlio::MapArchive restored{0.2};
    fastlio::MapMetadata restored_metadata;
    ASSERT_TRUE(restored.load(pcd, restored_metadata));
    EXPECT_EQ(restored.cloud().size(), archive.cloud().size());
    fastlio::OccupancyGrid2D restored_grid{fastlio::Grid2DConfig{}};
    ASSERT_TRUE(restored_grid.load(pcd, YAML::LoadFile(pcd + ".yaml")["pcd_fingerprint"].as<std::string>()));
    EXPECT_EQ(restored_grid.occupancy(), grid.occupancy());
    const auto config = YAML::LoadFile((root / saved.at("config").get<std::string>()).string())["/**"]["ros__parameters"];
    EXPECT_TRUE(config["mapping_2d.enabled"].as<bool>());
    EXPECT_EQ(config["max_iteration"].as<int>(), 3);
    EXPECT_DOUBLE_EQ(config["filter_size_map"].as<double>(), 0.2);
    EXPECT_EQ(config["common.lid_topic"].as<std::string>(), "/points");
    EXPECT_EQ(config["mapping.extrinsic_T"].as<std::vector<double>>(), (std::vector<double>{0, 0, -0.15}));
    const auto parsed = rclcpp::parameter_map_from_yaml_file(
        (root / saved.at("config").get<std::string>()).string());
    bool saw_extrinsics = false;
    for (const auto &parameter : parsed.at("/**")) {
        if (parameter.get_name() == "mapping.extrinsic_T") {
            EXPECT_EQ(parameter.get_type(), rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
            EXPECT_EQ(parameter.as_double_array(), (std::vector<double>{0, 0, -0.15}));
            saw_extrinsics = true;
        }
    }
    EXPECT_TRUE(saw_extrinsics);
    const auto yaml_path = root / saved.at("map_2d_config").get<std::string>();
    EXPECT_TRUE(fs::exists(yaml_path.parent_path() / YAML::LoadFile(yaml_path.string())["image"].as<std::string>()));
}

TEST_F(MapBundle, FailureDoesNotPublishPartialMapOrChangeCatalog) {
    const auto first = save();
    const auto before = bytes(root / "maps.json");
    EXPECT_THROW(fastlio::save_map_bundle(root.string(), "output.pcd", true,
        [this](const std::string &pcd) {
            archive.save(pcd, metadata);
            throw std::runtime_error("Simulated 2D write failure");
        }), std::runtime_error);
    EXPECT_EQ(bytes(root / "maps.json"), before);
    EXPECT_EQ(save().at("map_id"), 2);
    no_pending();
}

TEST_F(MapBundle, FirstFailureAndMissingFilesDoNotCreateCatalog) {
    EXPECT_THROW(fastlio::save_map_bundle(root.string(), "output.pcd", true,
        [this](const std::string &pcd) { write_map(pcd, false); }), std::runtime_error);
    EXPECT_FALSE(fs::exists(root / "maps.json"));
    EXPECT_EQ(save().at("map_id"), 1);
    no_pending();
}

TEST_F(MapBundle, CorruptCatalogIsPreservedAndRejectedBeforeWriting) {
    std::ofstream(root.string() + "/maps.json") << "{broken";
    bool called = false;
    EXPECT_THROW(fastlio::save_map_bundle(root.string(), "output.pcd", true,
        [&called](const std::string &) { called = true; }), std::exception);
    EXPECT_FALSE(called);
    EXPECT_EQ(bytes(root / "maps.json"), "{broken");
    no_pending();
}

TEST_F(MapBundle, RejectsDuplicateIdsAndInvalidSequence) {
    save();
    auto catalog = read(root / "maps.json");
    catalog["maps"].push_back(catalog["maps"][0]);
    std::ofstream(root.string() + "/maps.json") << catalog;
    EXPECT_THROW(save(), std::runtime_error);
    catalog["maps"].erase(1);
    catalog["next_id"] = 1;
    std::ofstream(root.string() + "/maps.json") << catalog;
    EXPECT_THROW(save(), std::runtime_error);
}

TEST_F(MapBundle, SkipsUnindexedDirectoryAndKeepsSequenceAfterDeletion) {
    fs::create_directory(root / "map_000005_20000101_000000");
    EXPECT_EQ(save().at("map_id"), 6);
    auto catalog = read(root / "maps.json");
    fs::remove_all(root / catalog["maps"][0]["directory"].get<std::string>());
    catalog["maps"] = json::array();
    std::ofstream(root.string() + "/maps.json") << catalog;
    EXPECT_EQ(save().at("map_id"), 7);
    EXPECT_TRUE(fs::is_directory(root / "map_000005_20000101_000000"));
}

TEST_F(MapBundle, ConcurrentSaveIsRejectedWithoutDamagingOuterSave) {
    const auto result = fastlio::save_map_bundle(root.string(), "output.pcd", true,
        [this](const std::string &pcd) {
            EXPECT_THROW(save(), std::runtime_error);
            write_map(pcd);
        });
    EXPECT_EQ(result.at("map_id"), 1);
    EXPECT_EQ(save().at("map_id"), 2);
}

TEST_F(MapBundle, ThreeDimensionalOnlyConfigDoesNotAdvertiseTwoDimensionalFiles) {
    const auto saved = save(false);
    EXPECT_FALSE(saved.contains("map_2d"));
    EXPECT_TRUE(fs::exists(root / saved.at("config").get<std::string>()));
}

TEST_F(MapBundle, MissingLatestMapFailsInsteadOfSilentlySelectingAnotherMap) {
    EXPECT_TRUE(fastlio::latest_bundle_map(root.string()).empty());
    const auto saved = save();
    fs::remove(root / saved.at("map_3d").get<std::string>());
    EXPECT_THROW(fastlio::latest_bundle_map(root.string()), std::runtime_error);
}

TEST_F(MapBundle, ExplicitIdSelectsItsCurrentRevisionInsteadOfTheHighestId) {
    const auto first = save();
    const auto second = save();
    const auto updated = save(true, 1);
    EXPECT_EQ(fastlio::bundle_map_by_id(root.string(), 1),
              (root / updated.at("map_3d").get<std::string>()).string());
    EXPECT_NE(fastlio::bundle_map_by_id(root.string(), 1),
              (root / first.at("map_3d").get<std::string>()).string());
    EXPECT_EQ(fastlio::bundle_map_by_id(root.string(), 2),
              (root / second.at("map_3d").get<std::string>()).string());
    EXPECT_EQ(fastlio::latest_bundle_map(root.string()),
              (root / second.at("map_3d").get<std::string>()).string());
}

TEST_F(MapBundle, UnknownExplicitIdNeverFallsBackToAnotherMap) {
    EXPECT_THROW(fastlio::bundle_map_by_id(root.string(), 1), std::runtime_error);
    EXPECT_FALSE(fs::exists(root / "maps.json"));
    save();
    EXPECT_THROW(fastlio::bundle_map_by_id(root.string(), 42), std::runtime_error);
    EXPECT_THROW(fastlio::bundle_map_by_id(root.string(), 0), std::runtime_error);
}

TEST_F(MapBundle, MissingRequestedPcdDoesNotSelectAnotherMap) {
    const auto first = save();
    save();
    fs::remove(root / first.at("map_3d").get<std::string>());
    EXPECT_THROW(fastlio::bundle_map_by_id(root.string(), 1), std::runtime_error);
    EXPECT_FALSE(fastlio::bundle_map_by_id(root.string(), 2).empty());
}

TEST_F(MapBundle, ExplicitIdLookupRejectsCorruptAndDuplicateCatalogs) {
    save();
    auto catalog = read(root / "maps.json");
    catalog["maps"].push_back(catalog["maps"][0]);
    std::ofstream(root.string() + "/maps.json") << catalog;
    EXPECT_THROW(fastlio::bundle_map_by_id(root.string(), 1), std::runtime_error);
    std::ofstream(root.string() + "/maps.json") << "{broken";
    EXPECT_THROW(fastlio::bundle_map_by_id(root.string(), 1), std::exception);
    EXPECT_EQ(bytes(root / "maps.json"), "{broken");
}

TEST_F(MapBundle, UpdatesKeepIdReplaceOnlyTheirEntryAndPreserveHistory) {
    const auto first = save();
    const auto second = save();
    const auto original = bytes(root / first.at("map_3d").get<std::string>());
    archive.add(10, 10, 0, 2);
    const auto updated = save(true, 1);
    EXPECT_EQ(updated.at("map_id"), 1);
    EXPECT_EQ(updated.at("revision"), 2);
    EXPECT_EQ(updated.at("created_at"), first.at("created_at"));
    EXPECT_TRUE(updated.contains("updated_at"));
    EXPECT_NE(updated.at("directory"), first.at("directory"));
    EXPECT_EQ(bytes(root / first.at("map_3d").get<std::string>()), original);
    EXPECT_NE(bytes(root / updated.at("map_3d").get<std::string>()), original);
    const auto catalog = read(root / "maps.json");
    ASSERT_EQ(catalog.at("maps").size(), 2u);
    EXPECT_EQ(catalog.at("next_id"), 3);
    EXPECT_EQ(catalog.at("maps")[0], updated);
    EXPECT_EQ(catalog.at("maps")[1], second);
    const auto again = save(true, 1);
    EXPECT_EQ(again.at("map_id"), 1);
    EXPECT_EQ(again.at("revision"), 3);
    EXPECT_NE(again.at("directory"), updated.at("directory"));
    EXPECT_TRUE(fs::exists(root / updated.at("map_3d").get<std::string>()));
    EXPECT_EQ(save().at("map_id"), 3);
    no_pending();
}

TEST_F(MapBundle, UpdateFailureKeepsPreviousVersionAndNumberSequence) {
    const auto first = save();
    const auto before = bytes(root / "maps.json");
    const auto original = bytes(root / first.at("map_3d").get<std::string>());
    EXPECT_THROW(fastlio::save_map_bundle(root.string(), "output.pcd", true,
        [this](const std::string &pcd) {
            archive.save(pcd, metadata);
            throw std::runtime_error("Simulated update failure");
        }, 1), std::runtime_error);
    EXPECT_EQ(bytes(root / "maps.json"), before);
    EXPECT_EQ(bytes(root / first.at("map_3d").get<std::string>()), original);
    EXPECT_EQ(save(true, 1).at("revision"), 2);
    EXPECT_EQ(save().at("map_id"), 2);
    no_pending();
}

TEST_F(MapBundle, UnknownUpdateIdIsRejectedBeforeWriting) {
    save();
    const auto before = bytes(root / "maps.json");
    bool called = false;
    EXPECT_THROW(fastlio::save_map_bundle(root.string(), "output.pcd", true,
        [&called](const std::string &) { called = true; }, 42), std::runtime_error);
    EXPECT_FALSE(called);
    EXPECT_EQ(bytes(root / "maps.json"), before);
}

TEST_F(MapBundle, IdentifiesCurrentAndHistoricalSnapshotsForResume) {
    const auto first = save();
    const auto old_path = (root / first.at("map_3d").get<std::string>()).string();
    EXPECT_EQ(fastlio::identify_map_bundle(old_path).at("map_id"), 1);
    const auto updated = save(true, 1);
    const auto current_path = (root / updated.at("map_3d").get<std::string>()).string();
    for (const auto &path : {old_path, current_path}) {
        const auto identity = fastlio::identify_map_bundle(path);
        EXPECT_EQ(identity.at("map_id"), 1);
        EXPECT_EQ(identity.at("map_root"), fs::canonical(root).string());
    }
    // A legacy, unregistered PCD gets an ID on its first resume save only.
    const auto legacy = root / "legacy.pcd";
    fs::copy_file(current_path, legacy);
    EXPECT_TRUE(fastlio::identify_map_bundle(legacy.string()).empty());
}

TEST_F(MapBundle, ExistingCatalogWithoutRevisionSupportsStableIdUpdates) {
    save();
    auto catalog = read(root / "maps.json");
    catalog["maps"][0].erase("revision");
    std::ofstream(root.string() + "/maps.json") << catalog;
    const auto updated = save(true, 1);
    EXPECT_EQ(updated.at("map_id"), 1);
    EXPECT_EQ(updated.at("revision"), 2);
    EXPECT_EQ(read(root / "maps.json").at("maps").size(), 1u);
}

TEST_F(MapBundle, SnapshotWithDeletedIdOrMissingCatalogCannotBeSilentlyRenumbered) {
    const auto first = save();
    const auto path = (root / first.at("map_3d").get<std::string>()).string();
    auto catalog = read(root / "maps.json");
    catalog["maps"] = json::array();
    std::ofstream(root.string() + "/maps.json") << catalog;
    EXPECT_THROW(fastlio::identify_map_bundle(path), std::runtime_error);
    fs::remove(root / "maps.json");
    EXPECT_THROW(fastlio::identify_map_bundle(path), std::runtime_error);
}
}  // namespace
