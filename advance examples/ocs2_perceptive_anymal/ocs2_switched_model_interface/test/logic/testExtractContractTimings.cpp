//
// Created by rgrandia on 17.03.20.
//
// extractContactTimings：eventTimes + 每相位接触标志 → {start, end}。
//
// 覆盖：单相、相邻同状态合并、一次开关、多次开关（开头着地 / 开头摆动）。
// 边界着地用 NaN；全程摆动得到空向量。
// eventTimes.size() + 1 必须等于 contactFlags.size()。
//

#include <gtest/gtest.h>

#include "ocs2_switched_model_interface/logic/SingleLegLogic.h"

using namespace switched_model;

TEST(TestFootPlanner, extractPhases_SinglePhase) {
  std::vector<double> eventTimes = {};
  std::vector<bool> contactFlags;

  // Single stance phase
  contactFlags = {true};
  auto contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_TRUE(std::isnan(contactPhases.front().start));
  ASSERT_TRUE(std::isnan(contactPhases.front().end));

  // Single swing phase
  contactFlags = {false};
  contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_TRUE(contactPhases.empty());
}

TEST(TestFootPlanner, extractPhases_MergePhases) {
  std::vector<double> eventTimes = {0.5};
  std::vector<bool> contactFlags;

  // Single stance phase
  contactFlags = {true, true};
  auto contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_TRUE(std::isnan(contactPhases.front().start));
  ASSERT_TRUE(std::isnan(contactPhases.front().end));

  // Single swing phase
  contactFlags = {false, false};
  contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_TRUE(contactPhases.empty());
}

TEST(TestFootPlanner, extractPhases_singleSwitch) {
  std::vector<double> eventTimes;
  std::vector<bool> contactFlags;

  // Switched phase
  eventTimes = {0.5};
  contactFlags = {false, true};
  auto contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_EQ(contactPhases.size(), 1);
  ASSERT_DOUBLE_EQ(contactPhases.front().start, eventTimes.front());
  ASSERT_TRUE(std::isnan(contactPhases.front().end));

  // change switching direction
  contactFlags = {true, false};
  contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_EQ(contactPhases.size(), 1);
  ASSERT_TRUE(std::isnan(contactPhases.front().start));
  ASSERT_DOUBLE_EQ(contactPhases.front().end, eventTimes.front());
}

TEST(TestFootPlanner, extractPhases_multiSwitch_startContact) {
  std::vector<double> eventTimes;
  std::vector<bool> contactFlags;

  eventTimes = {1.0, 2.0, 3.0, 4.0};
  contactFlags = {true, true, false, false, true};
  auto contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_EQ(contactPhases.size(), 2);
  // contact phase 1
  ASSERT_TRUE(std::isnan(contactPhases[0].start));
  ASSERT_DOUBLE_EQ(contactPhases[0].end, eventTimes[1]);
  // contact phase 2
  ASSERT_DOUBLE_EQ(contactPhases[1].start, eventTimes[3]);
  ASSERT_TRUE(std::isnan(contactPhases[1].end));
}

TEST(TestFootPlanner, extractPhases_multiSwitch_startSwing) {
  std::vector<double> eventTimes;
  std::vector<bool> contactFlags;

  eventTimes = {1.0, 2.0, 3.0, 4.0};
  contactFlags = {false, false, true, true, false};
  auto contactPhases = extractContactTimings(eventTimes, contactFlags);
  ASSERT_EQ(contactPhases.size(), 1);
  // contact phase 1
  ASSERT_DOUBLE_EQ(contactPhases[0].start, eventTimes[1]);
  ASSERT_DOUBLE_EQ(contactPhases[0].end, eventTimes[3]);
}
