// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include <array>
#include <csignal>
#include <fcntl.h>
#include <filesystem>
#include <sys/wait.h>
#include <unistd.h>
#include <variant>

#include <gtest/gtest.h>

#include "single_instance_lock.hpp"

namespace {

struct ReplacementPath {
  std::filesystem::path current;
  std::filesystem::path displaced;

  ReplacementPath() {
    std::array<char, 64> name{"/tmp/fake-vel-decoy-XXXXXX"};
    const int descriptor = ::mkstemp(name.data());
    if (descriptor >= 0) {
      ::close(descriptor);
      current = name.data();
      displaced = current.string() + "-inode-a";
    }
  }

  ~ReplacementPath() {
    std::filesystem::remove(current);
    std::filesystem::remove(displaced);
  }

  bool replace() const {
    if (::rename(current.c_str(), displaced.c_str()) != 0) {
      return false;
    }
    const int replacement =
        ::open(current.c_str(), O_RDWR | O_CREAT | O_EXCL, 0600);
    return replacement >= 0 && ::close(replacement) == 0;
  }
};

TEST(SingleInstanceLock, RejectsDuplicateAndRecoversAfterRelease) {
  // Given: one owner holds the fixed per-UID abstract socket name.
  auto first = fake_vel_transform::SingleInstanceLock::acquire_production();
  ASSERT_TRUE(
      std::holds_alternative<fake_vel_transform::SingleInstanceLock>(first));

  // When: a second owner requests the same abstract namespace.
  const auto second =
      fake_vel_transform::SingleInstanceLock::acquire_production();

  // Then: the duplicate fails and release permits immediate recovery.
  ASSERT_TRUE(std::holds_alternative<fake_vel_transform::LockError>(second));
  EXPECT_EQ(std::get<fake_vel_transform::LockError>(second),
            fake_vel_transform::LockError::ownership_unavailable);
  first = fake_vel_transform::LockError::socket_failed;
  const auto recovered =
      fake_vel_transform::SingleInstanceLock::acquire_production();
  EXPECT_TRUE(std::holds_alternative<fake_vel_transform::SingleInstanceLock>(
      recovered));
}

TEST(SingleInstanceLock, RejectsSecondOwnerAfterFilesystemInodeReplacement) {
  // Given: abstract owner A is held while an unrelated pathname changes inode.
  ReplacementPath decoy;
  ASSERT_FALSE(decoy.current.empty());
  auto first = fake_vel_transform::SingleInstanceLock::acquire_production();
  ASSERT_TRUE(
      std::holds_alternative<fake_vel_transform::SingleInstanceLock>(first));
  ASSERT_TRUE(decoy.replace());

  // When: owner B requests the same abstract namespace after path replacement.
  const auto second =
      fake_vel_transform::SingleInstanceLock::acquire_production();

  // Then: inode substitution is irrelevant until abstract owner A releases.
  ASSERT_TRUE(std::holds_alternative<fake_vel_transform::LockError>(second));
  EXPECT_EQ(std::get<fake_vel_transform::LockError>(second),
            fake_vel_transform::LockError::ownership_unavailable);
  first = fake_vel_transform::LockError::socket_failed;
  const auto recovered =
      fake_vel_transform::SingleInstanceLock::acquire_production();
  EXPECT_TRUE(std::holds_alternative<fake_vel_transform::SingleInstanceLock>(
      recovered));
}

TEST(SingleInstanceLock, RecoversAfterAbruptOwnerDeath) {
  // Given: a child process owns an abstract socket and reports readiness.
  std::array<int, 2> readiness{};
  ASSERT_EQ(::pipe(readiness.data()), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(readiness[0]);
    auto ownership =
        fake_vel_transform::SingleInstanceLock::acquire_production();
    const char result =
        std::holds_alternative<fake_vel_transform::SingleInstanceLock>(
            ownership)
            ? '1'
            : '0';
    if (::write(readiness[1], &result, 1U) != 1) {
      ::_exit(2);
    }
    if (result == '1') {
      ::pause();
    }
    ::_exit(1);
  }
  ::close(readiness[1]);
  char ready = '0';
  ASSERT_EQ(::read(readiness[0], &ready, 1U), 1);
  ::close(readiness[0]);
  ASSERT_EQ(ready, '1');

  // When: the owner dies abruptly without cooperative cleanup.
  ASSERT_EQ(::kill(child, SIGKILL), 0);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);

  // Then: kernel descriptor cleanup releases the namespace immediately.
  ASSERT_TRUE(WIFSIGNALED(status));
  const auto recovered =
      fake_vel_transform::SingleInstanceLock::acquire_production();
  EXPECT_TRUE(std::holds_alternative<fake_vel_transform::SingleInstanceLock>(
      recovered));
}

TEST(SingleInstanceLock, RejectsConcurrentForkedOwner) {
  // Given: the parent holds the sole fixed production namespace.
  auto ownership = fake_vel_transform::SingleInstanceLock::acquire_production();
  ASSERT_TRUE(std::holds_alternative<fake_vel_transform::SingleInstanceLock>(
      ownership));
  std::array<int, 2> result_pipe{};
  ASSERT_EQ(::pipe(result_pipe.data()), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(result_pipe[0]);
    const auto second =
        fake_vel_transform::SingleInstanceLock::acquire_production();
    const char blocked =
        std::holds_alternative<fake_vel_transform::LockError>(second) &&
                std::get<fake_vel_transform::LockError>(second) ==
                    fake_vel_transform::LockError::ownership_unavailable
            ? '1'
            : '0';
    if (::write(result_pipe[1], &blocked, 1U) != 1) {
      ::_exit(2);
    }
    ::_exit(0);
  }

  // When/Then: the child cannot acquire any alternate ownership identity.
  ::close(result_pipe[1]);
  char blocked = '0';
  ASSERT_EQ(::read(result_pipe[0], &blocked, 1U), 1);
  ::close(result_pipe[0]);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  EXPECT_EQ(blocked, '1');
  EXPECT_TRUE(WIFEXITED(status));
}

} // namespace
