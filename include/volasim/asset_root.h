#ifndef VOLASIM_ASSET_ROOT_H
#define VOLASIM_ASSET_ROOT_H

#include <filesystem>
#include <optional>
#include <string>

// World files name their assets relative to the working directory
// ("./definitions/..."), so the sim has to run from a directory holding
// definitions/. That is the working directory when it has one, so a checkout's
// own assets win when run from the repo. Otherwise it is the directory the
// executable sits in, which the build fills with a copy, so the sim also runs
// when started by name from anywhere.
namespace volasim {

// Where to move to before loading, or nullopt to stay put: either the working
// directory already works, or nowhere better exists and loading will report
// the missing file.
inline std::optional<std::filesystem::path> assetRoot(
    const std::filesystem::path& cwd, const std::filesystem::path& exe_dir) {
  if (std::filesystem::is_directory(cwd / "definitions")) {
    return std::nullopt;
  }
  if (std::filesystem::is_directory(exe_dir / "definitions")) {
    return exe_dir;
  }
  return std::nullopt;
}

// A world the user named relative to where they ran the sim must still be
// found after moving to the asset root, so it is made absolute if it exists
// there. Anything else, the default world included, is left relative to the
// asset root. Not normalized: `link/../w.xml` follows the link before the
// `..`, which lexical normalization would drop.
inline std::string resolveWorldPath(const std::string&           world_path,
                                    const std::filesystem::path& cwd) {
  const std::filesystem::path path(world_path);
  if (path.is_relative() && std::filesystem::exists(cwd / path)) {
    return (cwd / path).string();
  }
  return world_path;
}

}  // namespace volasim

#endif
