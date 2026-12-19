/// @file test_once_warner.cpp
/// @brief Tests of the warner that prints each warning once

#include <gpu/once_warner.hpp>

#include <gtest/gtest.h>

#include <sstream>
#include <thread>
#include <vector>

namespace {

TEST(OnceWarner, PrintsAKeyOnce) {
  std::ostringstream out;
  lsfm::OnceWarner warner(out);
  EXPECT_TRUE(warner.warn("key", "first"));
  EXPECT_FALSE(warner.warn("key", "second"));
  EXPECT_NE(out.str().find("first"), std::string::npos);
  EXPECT_EQ(out.str().find("second"), std::string::npos);
}

TEST(OnceWarner, PrintsEachKeyOnce) {
  std::ostringstream out;
  lsfm::OnceWarner warner(out);
  EXPECT_TRUE(warner.warn("a", "message a"));
  EXPECT_TRUE(warner.warn("b", "message b"));
  EXPECT_NE(out.str().find("message a"), std::string::npos);
  EXPECT_NE(out.str().find("message b"), std::string::npos);
}

TEST(OnceWarner, PrintsOnceAcrossThreads) {
  std::ostringstream out;
  lsfm::OnceWarner warner(out);
  std::vector<std::thread> threads;
  threads.reserve(8);
  int printed = 0;
  std::mutex count_mutex;
  for (int i = 0; i < 8; ++i) {
    threads.emplace_back([&] {
      if (warner.warn("shared", "once")) {
        const std::lock_guard<std::mutex> lock(count_mutex);
        ++printed;
      }
    });
  }
  for (auto& thread : threads) thread.join();
  EXPECT_EQ(printed, 1);
}

}  // namespace
