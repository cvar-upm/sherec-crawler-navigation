// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#ifdef SCN_USE_GTEST
#include <gtest/gtest.h>
#define SCN_TEST_ENTRY(suite, name, function) TEST(suite, name) { function(); }
#else
#include <exception>
#include <iostream>
#define SCN_TEST_ENTRY(suite, name, function) \
  int main() { \
    try { function(); return 0; } \
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; } \
  }
#endif
