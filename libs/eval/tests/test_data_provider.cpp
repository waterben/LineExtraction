//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_data_provider.cpp
/// @brief Unit tests for evaluation data providers.
#include <eval/cv_data_provider.hpp>
#include <eval/cv_performance_task.hpp>
#include <eval/data_provider.hpp>
#include <eval/task.hpp>
#include <opencv2/imgcodecs.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <set>
#include <string>

namespace {

struct TestData : public lsfm::GenericInputData {
  TestData(const std::string& n, int v) : GenericInputData{n}, value(v) {}
  int value;
};

struct TestDataProvider : public lsfm::DataProvider<TestData> {
  TestDataProvider(const std::string& provider_name) : DataProvider(provider_name), data_(), pos_(0) {
    // Add some test data
    data_.emplace_back("item1", 10);
    data_.emplace_back("item2", 20);
    data_.emplace_back("item3", 30);
  }

  bool get(TestData& data) override {
    if (pos_ >= data_.size()) {
      return false;
    }
    data = data_[pos_++];
    return true;
  }

  void rewind() override { pos_ = 0; }

  void clear() override {
    data_.clear();
    pos_ = 0;
  }

 private:
  std::vector<TestData> data_;
  std::size_t pos_;
};

}  // namespace

TEST(DataProviderTest, ConstructorSetsName) {
  TestDataProvider provider("test_provider");
  EXPECT_EQ(provider.name, "test_provider");
}

TEST(DataProviderTest, GetData) {
  TestDataProvider provider("test_provider");
  TestData data("", 0);

  // Get first item
  EXPECT_TRUE(provider.get(data));
  EXPECT_EQ(data.name, "item1");
  EXPECT_EQ(data.value, 10);

  // Get second item
  EXPECT_TRUE(provider.get(data));
  EXPECT_EQ(data.name, "item2");
  EXPECT_EQ(data.value, 20);

  // Get third item
  EXPECT_TRUE(provider.get(data));
  EXPECT_EQ(data.name, "item3");
  EXPECT_EQ(data.value, 30);

  // No more data
  EXPECT_FALSE(provider.get(data));
}

TEST(DataProviderTest, Rewind) {
  TestDataProvider provider("test_provider");
  TestData data("", 0);

  // Consume all data
  provider.get(data);
  provider.get(data);
  provider.get(data);
  EXPECT_FALSE(provider.get(data));

  // Rewind and get first item again
  provider.rewind();
  EXPECT_TRUE(provider.get(data));
  EXPECT_EQ(data.name, "item1");
  EXPECT_EQ(data.value, 10);
}

TEST(DataProviderTest, Clear) {
  TestDataProvider provider("test_provider");
  TestData data("", 0);

  // Initially has data
  EXPECT_TRUE(provider.get(data));

  // Clear should remove all data
  provider.clear();
  EXPECT_FALSE(provider.get(data));
}

TEST(DataProviderTest, SharedPointer) {
  auto provider = std::make_shared<TestDataProvider>("shared_provider");
  EXPECT_EQ(provider->name, "shared_provider");

  lsfm::DataProvider<TestData>::PtrList providers;
  providers.push_back(provider);

  EXPECT_EQ(providers.size(), static_cast<size_t>(1));
  EXPECT_EQ(providers[0]->name, "shared_provider");
}

namespace {

/// @brief A folder that is removed with the test.
class ImageFolder {
 public:
  ImageFolder() : path_(std::filesystem::path(::testing::TempDir()) / "lsfm_cv_data_provider") {
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_);
  }
  ~ImageFolder() {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }
  ImageFolder(const ImageFolder&) = delete;
  ImageFolder& operator=(const ImageFolder&) = delete;

  const std::filesystem::path& path() const { return path_; }

 private:
  std::filesystem::path path_;
};

}  // namespace

TEST(FileCVDataProviderTest, SkipsAFileThatIsNoImage) {
  const ImageFolder folder;
  const cv::Mat image(4, 4, CV_8UC3, cv::Scalar(1, 2, 3));
  for (const char* name : {"a.png", "c.png"}) ASSERT_TRUE(cv::imwrite((folder.path() / name).string(), image));
  std::ofstream(folder.path() / "b.png") << "not an image";
  std::ofstream(folder.path() / "d.png") << "not an image";

  lsfm::FileCVDataProvider provider(folder.path(), "images");
  lsfm::CVData data;
  std::set<std::string> names;
  while (provider.get(data)) {
    EXPECT_FALSE(data.src.empty());
    names.insert(data.name);
  }
  EXPECT_EQ(names, (std::set<std::string>{"a.png", "c.png"}));
}

TEST(FileCVPerformanceDataProviderTest, ImagesOfOneNameInSubfoldersKeepNamesOfTheirOwn) {
  const std::filesystem::path root = std::filesystem::path(::testing::TempDir()) / "same_file_names";
  std::filesystem::remove_all(root);
  const cv::Mat image = cv::Mat::zeros(4, 4, CV_8UC1);
  for (const char* scene : {"Adirondack", "Piano"}) {
    std::filesystem::create_directories(root / scene);
    ASSERT_TRUE(cv::imwrite((root / scene / "im0.png").string(), image));
  }
  ASSERT_TRUE(cv::imwrite((root / "top.png").string(), image));

  lsfm::FileCVPerformanceDataProvider provider(root, "MDB-Q");
  std::set<std::string> names;
  lsfm::CVPerformanceData data;
  while (provider.get(data)) names.insert(data.name);

  EXPECT_EQ(names, (std::set<std::string>{"MDB-Q_Adirondack_im0.png", "MDB-Q_Piano_im0.png", "top.png"}));
  std::filesystem::remove_all(root);
}
