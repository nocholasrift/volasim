#include <doctest.h>

#include <volasim/asset_root.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace fs = std::filesystem;

namespace {

// A scratch tree under the system temp dir, removed when the test ends.
struct ScratchDir {
  fs::path root;

  explicit ScratchDir(const std::string& name)
      : root(fs::temp_directory_path() / ("volasim_test_" + name)) {
    fs::remove_all(root);
    fs::create_directories(root);
  }
  ~ScratchDir() { fs::remove_all(root); }

  ScratchDir(const ScratchDir&)            = delete;
  ScratchDir& operator=(const ScratchDir&) = delete;

  fs::path make(const std::string& relative) const {
    fs::create_directories(root / relative);
    return root / relative;
  }
};

}  // namespace

TEST_CASE("a working directory with definitions/ is used as it is") {
  const ScratchDir dir("cwd_has_assets");
  const fs::path   cwd = dir.make("repo");
  dir.make("repo/definitions");
  const fs::path exe = dir.make("build/Release");
  dir.make("build/Release/definitions");

  // the checkout's own assets win over the build's copy
  CHECK_FALSE(volasim::assetRoot(cwd, exe));
}

TEST_CASE("without definitions/ here, the sim moves to the executable's") {
  const ScratchDir dir("exe_has_assets");
  const fs::path   cwd = dir.make("elsewhere");
  const fs::path   exe = dir.make("build/Release");
  dir.make("build/Release/definitions");

  const auto root = volasim::assetRoot(cwd, exe);
  REQUIRE(root);
  CHECK(*root == exe);
}

TEST_CASE("with no definitions/ anywhere, the sim stays put") {
  const ScratchDir dir("no_assets");
  CHECK_FALSE(
      volasim::assetRoot(dir.make("elsewhere"), dir.make("build/Release")));
}

TEST_CASE("a world named relative to the working directory survives the move") {
  const ScratchDir dir("world_path");
  const fs::path   cwd = dir.make("mine");
  std::ofstream(cwd / "my_world.xml") << "<world/>";

  CHECK(volasim::resolveWorldPath("my_world.xml", cwd) ==
        (cwd / "my_world.xml").string());

  // not here, so it is meant relative to the asset root: left alone
  CHECK(volasim::resolveWorldPath("./definitions/worlds/w.xml", cwd) ==
        "./definitions/worlds/w.xml");

  CHECK(volasim::resolveWorldPath("/abs/world.xml", cwd) == "/abs/world.xml");
}

TEST_CASE("a world reached through a symlink and .. still resolves") {
  const ScratchDir dir("world_symlink");
  const fs::path   cwd = dir.make("mine");
  dir.make("target/sub");
  std::ofstream(dir.root / "target" / "w.xml") << "<world/>";
  fs::create_directory_symlink(dir.root / "target" / "sub", cwd / "link");

  // link/.. is target/, not mine/: the path has to reach the same file
  const std::string resolved = volasim::resolveWorldPath("link/../w.xml", cwd);
  CHECK(fs::exists(resolved));
  CHECK(fs::equivalent(resolved, dir.root / "target" / "w.xml"));
}
