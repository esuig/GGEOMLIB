#pragma once

#include <filesystem>
#include <string>
#include <iostream>
#include <sstream>

#ifdef PUBLIC_TESTS
#include "../../libsrc/GGEOMLIB/CPolylinesList.h"
#endif PUBLIC_TESTS

bool RunTest(const std::string& f_test_name,
			 const std::filesystem::path& f_test_folder_path,
			 std::string& f_message);