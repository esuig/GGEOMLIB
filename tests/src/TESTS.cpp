
#include <iostream>
#include <filesystem>
#include <fstream>
#include <string>
#include <sstream>
#include <windows.h>

#include "RunTest.h"

int main(int argc, char* argv[])
{
	if (argc < 2)
	{
		std::cout << "usage: TESTS <cases folder>\n";
		return 2;
	}

	std::cout << "Start Testing" << std::endl;

	const std::filesystem::path l_cases_dir_path = argv[1];

	int l_tests_passed = 0;
	int l_test_failed = 0;
	for (const auto& l_entry : std::filesystem::directory_iterator(l_cases_dir_path))
	{
		if (!l_entry.is_directory())
		{
			continue;
		}
		const std::string l_test_name = l_entry.path().filename().string();
		std::string l_message;
		std::string l_message_detail;
		try
		{
			if (!RunTest(l_test_name, l_entry.path(), l_message_detail))
			{
				l_message = l_test_name;
				if (l_message_detail.empty())
				{
					l_message += " has failed/n";
				}
				else
				{
					l_message += " has failed (" + l_message_detail + ")";
				}
			}
		}
		catch (const std::exception& ex)
		{
			l_message = ex.what();
		}

		const std::string l_line = (l_message.empty() ? "PASS  " : "FAIL  ") + l_test_name + (l_message.empty() ? "" : "  -> " + l_message);
		std::cout << l_line << '\n';
		l_message.empty() ? ++l_tests_passed : ++l_test_failed;
	}

	const std::string l_summary = std::to_string(l_tests_passed) + " passed, " + std::to_string(l_test_failed) + " failed";
	std::cout << l_summary << '\n';

	std::cout << "Testing Concluded" << std::endl;
	std::cout << l_summary << std::endl;
	if (l_test_failed == 0)
	{
		return 0;
	}

	return 1;
}