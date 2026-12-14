// The persisted mission selection (docs/mission-and-behavior-layer.md,
// "Mission selection"): the store survives an executor restart and a reboot,
// the stored entry is restored only while it is installed with the same entry
// hash, and selection is refused while PX4 reports the vehicle armed or in the
// air.

#include <gtest/gtest.h>

#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_selection.hpp>

namespace mission = iii_drone::mission;

namespace {

constexpr const char * kSelectable = "field-hover";  // sim, hil, real; not the default
const std::string kHashA = "sha256:" + std::string(64, 'a');
const std::string kHashB = "sha256:" + std::string(64, 'b');

class TemporaryDirectory {
public:
    TemporaryDirectory() {
        std::string pattern = (std::filesystem::temp_directory_path() / "iii-mission-selection-XXXXXX").string();
        path_ = mkdtemp(pattern.data());
    }
    ~TemporaryDirectory() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }
    const std::filesystem::path & path() const { return path_; }
private:
    std::filesystem::path path_;
};

std::string Read(const std::filesystem::path & path) {
    std::ifstream stream(path);
    std::ostringstream text;
    text << stream.rdbuf();
    return text.str();
}

mission::StoredMissionSelection Selection(const std::string & id, const std::string & hash, const std::string & profile) {
    return mission::StoredMissionSelection{id, hash, profile, "2026-12-09T12:00:00Z"};
}

}  // namespace

TEST(MissionSelectionStoreTest, NothingStoredIsTheProfileDefault) {
    TemporaryDirectory directory;
    const mission::MissionSelectionStore store(directory.path() / "mission");
    const auto loaded = store.Load();
    EXPECT_FALSE(loaded.selection.has_value());
    EXPECT_TRUE(loaded.error.empty());
}

TEST(MissionSelectionStoreTest, SurvivesAnExecutorRestart) {
    TemporaryDirectory directory;
    {
        const mission::MissionSelectionStore store(directory.path() / "mission");
        store.Save(Selection("field-hover", kHashA, "real"));
    }
    // A new executor process: a new store on the same directory.
    const mission::MissionSelectionStore restarted(directory.path() / "mission");
    const auto loaded = restarted.Load();
    ASSERT_TRUE(loaded.selection.has_value()) << loaded.error;
    EXPECT_EQ(loaded.selection->catalog_id, "field-hover");
    EXPECT_EQ(loaded.selection->entry_hash, kHashA);
    EXPECT_EQ(loaded.selection->profile, "real");
    EXPECT_EQ(loaded.selection->selected_at, "2026-12-09T12:00:00Z");
}

TEST(MissionSelectionStoreTest, SurvivesASimulatedRebootAndAPowerCutDuringTheNextWrite) {
    TemporaryDirectory directory;
    const auto state = directory.path() / "mission";
    {
        const mission::MissionSelectionStore store(state);
        store.Save(Selection("field-hover", kHashA, "real"));
        // A replacement replaces it whole.
        store.Save(Selection("field-cycle", kHashB, "real"));
    }
    // The file is complete on disk, and no temporary file is left behind.
    const auto text = Read(state / mission::MissionSelectionStore::kFileName);
    EXPECT_NE(text.find("\"schema\": \"iii.mission-selection/v1\""), std::string::npos) << text;
    EXPECT_NE(text.find("field-cycle"), std::string::npos);
    int files = 0;
    for (const auto & item : std::filesystem::directory_iterator(state)) {
        (void)item;
        ++files;
    }
    EXPECT_EQ(files, 1);

    // The power is cut while a later selection is written: a partial
    // temporary file is left next to the store.
    {
        std::ofstream partial(state / "selection.json.tmp-424242");
        partial << "{\"schema\": \"iii.mission-sel";
    }
    // After the reboot only what the store holds counts.
    const mission::MissionSelectionStore rebooted(state);
    const auto loaded = rebooted.Load();
    ASSERT_TRUE(loaded.selection.has_value()) << loaded.error;
    EXPECT_EQ(loaded.selection->catalog_id, "field-cycle");
    EXPECT_EQ(loaded.selection->entry_hash, kHashB);
}

TEST(MissionSelectionStoreTest, ClearIsTheResetToTheProfileDefault) {
    TemporaryDirectory directory;
    const mission::MissionSelectionStore store(directory.path() / "mission");
    store.Save(Selection("field-hover", kHashA, "sim"));
    store.Clear();
    EXPECT_FALSE(store.Load().selection.has_value());
    EXPECT_FALSE(std::filesystem::exists(store.path()));
    EXPECT_NO_THROW(store.Clear());
}

TEST(MissionSelectionStoreTest, AnUnreadableFileIsReportedNotTrusted) {
    TemporaryDirectory directory;
    const auto state = directory.path() / "mission";
    std::filesystem::create_directories(state);
    const mission::MissionSelectionStore store(state);
    for (const std::string body : {
        std::string("not json"),
        std::string("{\"schema\": \"something-else\"}"),
        std::string("{\"schema\": \"iii.mission-selection/v1\", \"catalog_id\": \"/etc/passwd\", \"entry_hash\": \"") +
            kHashA + "\", \"profile\": \"sim\"}",
        std::string("{\"schema\": \"iii.mission-selection/v1\", \"catalog_id\": \"field-hover\", \"entry_hash\": \"x\", \"profile\": \"sim\"}"),
    }) {
        std::ofstream(store.path()) << body;
        const auto loaded = store.Load();
        EXPECT_FALSE(loaded.selection.has_value()) << body;
        EXPECT_FALSE(loaded.error.empty()) << body;
    }
}

TEST(MissionSelectionStoreTest, RefusesToStoreWithoutIdentityOrDirectory) {
    TemporaryDirectory directory;
    const mission::MissionSelectionStore store(directory.path() / "mission");
    EXPECT_THROW(store.Save(Selection("field-hover", "not-a-hash", "sim")), std::runtime_error);
    EXPECT_THROW(store.Save(Selection("../x", kHashA, "sim")), std::runtime_error);
    const mission::MissionSelectionStore nowhere{std::filesystem::path{}};
    EXPECT_THROW(nowhere.Save(Selection("field-hover", kHashA, "sim")), std::runtime_error);
}

TEST(MissionSelectionStoreTest, DefaultDirectoryIsTheMissionStateDirectoryOrUnderHome) {
    const char * saved_state = std::getenv("III_MISSION_STATE_DIR");
    const std::string saved = saved_state ? saved_state : "";
    setenv("III_MISSION_STATE_DIR", "/var/tmp/iii-test-mission", 1);
    EXPECT_EQ(mission::MissionSelectionStore::DefaultDirectory(), std::filesystem::path("/var/tmp/iii-test-mission"));
    unsetenv("III_MISSION_STATE_DIR");
    const char * home = std::getenv("HOME");
    if (home != nullptr && *home != '\0') {
        EXPECT_EQ(
            mission::MissionSelectionStore::DefaultDirectory(),
            std::filesystem::path(home) / ".local/state/iii/mission"
        );
    }
    if (saved_state != nullptr) setenv("III_MISSION_STATE_DIR", saved.c_str(), 1);
}

// --- restore against the installed catalog -------------------------------------

class MissionSelectionRestoreTest : public ::testing::Test {
protected:
    void SetUp() override { catalog_ = mission::MissionCatalog::LoadInstalled(); }

    mission::MissionSelectionStore::LoadResult Stored(
        const std::string & id, const std::string & hash, const std::string & profile
    ) {
        mission::MissionSelectionStore::LoadResult result;
        result.selection = Selection(id, hash, profile);
        return result;
    }

    mission::MissionCatalog::SharedPtr catalog_;
};

TEST_F(MissionSelectionRestoreTest, NothingStoredRunsTheProfileDefault) {
    const auto restore = mission::ResolveStoredSelection({}, *catalog_, "sim");
    EXPECT_EQ(restore.source, "default");
    EXPECT_EQ(restore.catalog_id, catalog_->defaultEntry("sim").id);
    EXPECT_TRUE(restore.note.empty());
}

TEST_F(MissionSelectionRestoreTest, TheSameEntryHashIsRestored) {
    const auto & entry = catalog_->entry(kSelectable);
    ASSERT_NE(entry.id, catalog_->defaultEntry("sim").id);
    const auto restore = mission::ResolveStoredSelection(Stored(kSelectable, entry.entry_hash, "sim"), *catalog_, "sim");
    EXPECT_EQ(restore.source, "restored");
    EXPECT_EQ(restore.catalog_id, kSelectable);
}

TEST_F(MissionSelectionRestoreTest, AChangedEntryHashFallsBackToTheDefaultAndSaysWhy) {
    const auto & entry = catalog_->entry(kSelectable);
    const std::string other = entry.entry_hash == kHashA ? kHashB : kHashA;
    const auto restore = mission::ResolveStoredSelection(Stored(kSelectable, other, "sim"), *catalog_, "sim");
    EXPECT_EQ(restore.source, "fallback");
    EXPECT_EQ(restore.catalog_id, catalog_->defaultEntry("sim").id);
    EXPECT_NE(restore.note.find("changed since it was selected"), std::string::npos) << restore.note;
    EXPECT_NE(restore.note.find(kSelectable), std::string::npos) << restore.note;
}

TEST_F(MissionSelectionRestoreTest, AnEntryNoLongerInstalledFallsBack) {
    const auto restore = mission::ResolveStoredSelection(Stored("retired-mission", kHashA, "sim"), *catalog_, "sim");
    EXPECT_EQ(restore.source, "fallback");
    EXPECT_EQ(restore.catalog_id, catalog_->defaultEntry("sim").id);
    EXPECT_NE(restore.note.find("no longer installed"), std::string::npos) << restore.note;
}

TEST_F(MissionSelectionRestoreTest, ASelectionOfAnotherProfileFallsBack) {
    const auto & entry = catalog_->entry(kSelectable);
    // Provisioned from real to hil: the old profile's selection is not restored.
    const auto restore = mission::ResolveStoredSelection(Stored(kSelectable, entry.entry_hash, "real"), *catalog_, "hil");
    EXPECT_EQ(restore.source, "fallback");
    EXPECT_EQ(restore.catalog_id, catalog_->defaultEntry("hil").id);
    EXPECT_NE(restore.note.find("real profile"), std::string::npos) << restore.note;
}

TEST_F(MissionSelectionRestoreTest, AnEntryNotAvailableInTheProfileFallsBack) {
    const auto & entry = catalog_->entry(kSelectable);
    const auto restore = mission::ResolveStoredSelection(
        Stored(kSelectable, entry.entry_hash, "opti_track"), *catalog_, "opti_track");
    EXPECT_EQ(restore.source, "fallback");
    EXPECT_EQ(restore.catalog_id, catalog_->defaultEntry("opti_track").id);
    EXPECT_NE(restore.note.find("not available in the opti_track profile"), std::string::npos) << restore.note;
}

TEST_F(MissionSelectionRestoreTest, AnUnreadableStoreFallsBack) {
    mission::MissionSelectionStore::LoadResult unreadable;
    unreadable.error = "selection.json is not valid JSON";
    const auto restore = mission::ResolveStoredSelection(unreadable, *catalog_, "sim");
    EXPECT_EQ(restore.source, "fallback");
    EXPECT_EQ(restore.catalog_id, catalog_->defaultEntry("sim").id);
    EXPECT_NE(restore.note.find("unreadable"), std::string::npos) << restore.note;
}

TEST_F(MissionSelectionRestoreTest, AStoreWrittenAndReadBackIsRestoredAfterARestart) {
    TemporaryDirectory directory;
    const auto & entry = catalog_->entry(kSelectable);
    mission::MissionSelectionStore(directory.path()).Save(Selection(kSelectable, entry.entry_hash, "sim"));
    const auto restore = mission::ResolveStoredSelection(
        mission::MissionSelectionStore(directory.path()).Load(), *catalog_, "sim");
    EXPECT_EQ(restore.source, "restored");
    EXPECT_EQ(restore.catalog_id, kSelectable);
}

// --- the vehicle refusal ----------------------------------------------------------

namespace {

mission::SelectionVehicleEvidence Evidence(bool armed, bool landed, double age_s = 0.1) {
    mission::SelectionVehicleEvidence evidence;
    px4_msgs::msg::VehicleStatus status{};
    status.arming_state = armed
        ? px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED
        : px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    px4_msgs::msg::VehicleLandDetected land{};
    land.landed = landed;
    const rclcpp::Time now(1000, 0, RCL_STEADY_TIME);
    const auto received = now - rclcpp::Duration::from_seconds(age_s);
    evidence.status = status;
    evidence.status_received = received;
    evidence.land = land;
    evidence.land_received = received;
    return evidence;
}

const rclcpp::Time kNow(1000, 0, RCL_STEADY_TIME);

}  // namespace

TEST(MissionSelectionVehicleTest, ArmedIsRefusedOnEveryProfile) {
    for (const std::string profile : {"real", "opti_track", "sim", "hil"}) {
        const auto refusal = mission::SelectionVehicleRefusal(Evidence(true, true), kNow, profile);
        EXPECT_EQ(refusal, "PX4 reports the vehicle armed") << profile;
    }
}

TEST(MissionSelectionVehicleTest, InTheAirIsRefusedOnEveryProfile) {
    for (const std::string profile : {"real", "opti_track", "sim", "hil"}) {
        const auto refusal = mission::SelectionVehicleRefusal(Evidence(false, false), kNow, profile);
        EXPECT_EQ(refusal, "PX4 reports the vehicle in the air") << profile;
    }
}

TEST(MissionSelectionVehicleTest, DisarmedAndLandedMaySelect) {
    for (const std::string profile : {"real", "opti_track", "sim", "hil"}) {
        EXPECT_EQ(mission::SelectionVehicleRefusal(Evidence(false, true), kNow, profile), "") << profile;
    }
}

TEST(MissionSelectionVehicleTest, AnAircraftMustBeConfirmedDisarmedAndLanded) {
    for (const std::string profile : {"real", "opti_track"}) {
        EXPECT_NE(
            mission::SelectionVehicleRefusal(mission::SelectionVehicleEvidence{}, kNow, profile)
                .find("not confirmed disarmed"),
            std::string::npos
        ) << profile;
        const auto stale = mission::SelectionVehicleRefusal(Evidence(false, true, 5.0), kNow, profile);
        EXPECT_NE(stale.find("5.0 s old"), std::string::npos) << stale;
        auto no_land = Evidence(false, true);
        no_land.land.reset();
        EXPECT_NE(
            mission::SelectionVehicleRefusal(no_land, kNow, profile).find("not confirmed landed"),
            std::string::npos
        ) << profile;
    }
}

TEST(MissionSelectionVehicleTest, SimAndHilPassWithoutFreshSamples) {
    for (const std::string profile : {"sim", "hil"}) {
        EXPECT_EQ(mission::SelectionVehicleRefusal(mission::SelectionVehicleEvidence{}, kNow, profile), "") << profile;
        // A stale armed sample is not evidence of an armed vehicle now.
        EXPECT_EQ(mission::SelectionVehicleRefusal(Evidence(true, false, 5.0), kNow, profile), "") << profile;
    }
}
