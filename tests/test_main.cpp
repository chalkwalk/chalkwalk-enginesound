#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>
#include "es/Version.h"
#include <string>

TEST_CASE("version_is_set") { CHECK(std::string(es::kVersion).size() > 0); }
