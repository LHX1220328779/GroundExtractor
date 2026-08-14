#include "groundextractor/io/input_catalog.hpp"

#include <algorithm>
#include <stdexcept>
#include <unordered_map>

namespace groundextractor {
namespace {

std::string lowerExtension(const fs::path& path) {
  std::string extension = path.extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
  return extension;
}

}  // namespace

bool InputCatalog::isSupportedFile(const fs::path& path) {
  static const std::set<std::string> extensions{
      ".bin", ".npy", ".pcd", ".json", ".csv", ".jpg", ".jpeg", ".png", ".txt"};
  return fs::is_regular_file(path) && extensions.count(lowerExtension(path)) > 0U;
}

bool InputCatalog::isBagDirectory(const fs::path& path) {
  return fs::is_directory(path) && lowerExtension(path) == ".bag";
}

std::vector<InputItem> InputCatalog::collectFolder(const fs::path& root) {
  if (!fs::is_directory(root)) {
    throw std::invalid_argument("输入目录不存在或不是目录: " + root.string());
  }

  std::vector<InputItem> items;
  if (isBagDirectory(root)) {
    items.push_back({fs::weakly_canonical(root), root.filename(), true});
    return items;
  }

  std::error_code error;
  for (fs::recursive_directory_iterator iterator(root, fs::directory_options::skip_permission_denied,
                                                 error), end;
       iterator != end; iterator.increment(error)) {
    if (error) {
      error.clear();
      continue;
    }
    const fs::path path = iterator->path();
    if (isBagDirectory(path)) {
      items.push_back({fs::weakly_canonical(path), fs::relative(path, root), true});
      iterator.disable_recursion_pending();
    } else if (isSupportedFile(path)) {
      items.push_back({fs::weakly_canonical(path), fs::relative(path, root), false});
    }
  }
  std::sort(items.begin(), items.end(), [](const InputItem& left, const InputItem& right) {
    return left.relativePath.generic_string() < right.relativePath.generic_string();
  });
  return items;
}

std::vector<InputItem> InputCatalog::collectFiles(const std::vector<fs::path>& files) {
  std::vector<InputItem> items;
  items.reserve(files.size());
  std::unordered_map<std::string, int> duplicateNames;
  for (const fs::path& file : files) {
    if (!isSupportedFile(file) && !isBagDirectory(file)) {
      continue;
    }
    fs::path relative = file.filename();
    const std::string key = relative.generic_string();
    const int duplicateIndex = duplicateNames[key]++;
    if (duplicateIndex > 0) {
      relative = fs::path(file.stem().string() + "_" + std::to_string(duplicateIndex) +
                          file.extension().string());
    }
    items.push_back({fs::weakly_canonical(file), relative, fs::is_directory(file)});
  }
  return items;
}

fs::path InputCatalog::outputPath(const InputItem& item, const fs::path& outputRoot,
                                  const std::optional<std::string>& extension) {
  fs::path relative = item.relativePath;
  if (extension.has_value()) {
    relative.replace_extension(*extension);
  }
  const fs::path destination = (outputRoot / relative).lexically_normal();
  const fs::path normalizedRoot = outputRoot.lexically_normal();
  const std::string rootText = normalizedRoot.generic_string();
  const std::string destinationText = destination.generic_string();
  if (destinationText != rootText && destinationText.rfind(rootText + "/", 0) != 0) {
    throw std::runtime_error("拒绝写出到目标根目录之外: " + destination.string());
  }
  return destination;
}

std::vector<fs::path> InputCatalog::standardLidarBins(const fs::path& root) {
  std::vector<fs::path> files;
  const auto accept = [&files](const fs::path& path) {
    if (path.extension() == ".bin" && path.parent_path().filename() == "LIDAR_CAR")
      files.push_back(path);
  };
  if (fs::is_regular_file(root)) {
    accept(root);
  } else if (fs::is_directory(root)) {
    std::error_code error;
    for (fs::recursive_directory_iterator iterator(root, fs::directory_options::skip_permission_denied, error), end;
         iterator != end; iterator.increment(error)) {
      if (error) { error.clear(); continue; }
      if (iterator->is_regular_file()) accept(iterator->path());
    }
  }
  std::sort(files.begin(), files.end());
  files.erase(std::unique(files.begin(), files.end()), files.end());
  return files;
}

std::vector<fs::path> InputCatalog::standardLidarBins(const std::vector<InputItem>& inputs) {
  std::vector<fs::path> files;
  for (const InputItem& item : inputs) {
    std::vector<fs::path> current = standardLidarBins(item.sourcePath);
    files.insert(files.end(), current.begin(), current.end());
  }
  std::sort(files.begin(), files.end());
  files.erase(std::unique(files.begin(), files.end()), files.end());
  return files;
}

}  // namespace groundextractor
