#include "RunTest.h"

#include "RunTest.h"

#include <fstream>
#include <string>
#include <filesystem>

static inline bool CompareFiles(const std::filesystem::path& f_file_path_1,
								const std::filesystem::path& f_file_path_2)
{
	std::ifstream l_in_file_1(f_file_path_1);
	std::ifstream l_in_file_2(f_file_path_2);

	if (!l_in_file_1.is_open() || !l_in_file_2.is_open())
	{
		return false;
	}

	std::string l_line_1;
	std::string l_line_2;

	while (true)
	{
		bool l_eof1 = !std::getline(l_in_file_1, l_line_1);
		bool l_eof2 = !std::getline(l_in_file_2, l_line_2);

		if (l_eof1 || l_eof2)
		{
			return l_eof1 == l_eof2;
		}

		if (l_line_1 != l_line_2)
		{
			return false;
		}
	}
}

/**
* @brief Reads a list of 2D profiles from a text file.
*
* The input file must contain one section per profile. Each section starts
* with a profile header in the format "[profile N]", followed by a header
* specifying the point coordinates ("X Y Z"). Each subsequent line contains
* the X, Y and Z coordinates of one point, separated by whitespace.
* The Z coordinate is read from the file but ignored when constructing CPoint2.
* Empty lines are used to separate profiles.
*
* @param[out] f_prf_list Output list of profiles. Each profile is represented
*                        as a vector of CPoint2 points. Profiles are appended
*                        to the existing list; the list is not cleared.
* @param[in]  f_txt_filepath Full path to the input text file.
*
* @return true if the file is opened and parsed successfully; false if the
*         file cannot be opened or its contents do not match the expected
*         format.
*
* @note The file is expected to use whitespace-separated numeric coordinates.
*       The decimal separator must be compatible with the active stream locale.
*
* @par Example input file:
* @code
* [profile 0]
* X Y Z
* 1.123456789012345 2.123456789012345 0.000000000000000
* 3.123456789012345 4.123456789012345 0.000000000000000
* 5.123456789012345 6.123456789012345 0.000000000000000
*
* [profile 1]
* X Y Z
* 10.000000000000000 20.000000000000000 0.000000000000000
* 30.000000000000000 40.000000000000000 0.000000000000000
* @endcode
*
* @par Example usage:
* @code
* std::vector<std::vector<CPoint2>> l_prf_list;
*
* if (!ReadProfilesFromTxtFile(l_prf_list, L"C:\\temp\\profiles.txt"))
* {
*     // Handle file or parsing error.
* }
* @endcode
*/
static inline bool ReadProfilesFromTxtFile(ggeomlib::CPolylinesList& f_prf_list,
										   const std::filesystem::path& f_file_path)
{
	std::wifstream l_file(f_file_path);

	if (!l_file.is_open())
	{
		return false;
	}

	std::wstring l_line;

	while (std::getline(l_file, l_line))
	{
		if (l_line.empty())
		{
			continue;
		}

		if (l_line.rfind(L"[profile ", 0) != 0)
		{
			return false;
		}

		if (!std::getline(l_file, l_line))
		{
			return false;
		}

		f_prf_list.emplace_back();
		auto& l_prf = f_prf_list.back();

		while (std::getline(l_file, l_line))
		{
			if (l_line.empty())
			{
				break;
			}

			if (l_line.rfind(L"[profile ", 0) == 0)
			{
				return false;
			}

			double l_x = 0.0;
			double l_y = 0.0;
			double l_z = 0.0;
			std::wistringstream l_stream(l_line);

			if (!(l_stream >> l_x >> l_y >> l_z))
			{
				return false;
			}

			l_prf.push_back(ggeomlib::CPoint3(l_x, l_y, l_z));
		}
	}

	if (l_file.bad())
	{
		return false;
	}

	return true;
}

static inline bool WriteProfilesToTxtFile(const ggeomlib::CPolylinesList& f_prfs, 
										  const std::filesystem::path& f_file_path)
{
	std::wofstream l_file(f_file_path);

	if (!l_file.is_open())
	{
		return false;
	}
	l_file << std::fixed << std::setprecision(15);

	size_t l_prf_idx = 0;

	for (const auto& l_prf : f_prfs)
	{
		l_file << L"[profile " << l_prf_idx++ << L"]\n";
		l_file << L"X Y Z\n";

		for (const auto& l_pt : l_prf)
		{
			l_file << l_pt.m_x << L' '
				<< l_pt.m_y << L' '
				<< l_pt.m_z << L'\n';
		}

		l_file << L'\n';
	}

	return l_file.good();
}

inline static bool RunSingleCase(const ggeomlib::CPolylinesList& f_prf_list,
							     const std::filesystem::path& f_test_folder_path, 
							     const double f_offset, 
							     const int f_case_id,
							     const double f_arc_approximation_tol,
							     std::string& f_message)
{
	ggeomlib::CPolylinesList l_out_list;
	std::filesystem::path l_result_file_path = f_test_folder_path / "OutFile.txt";
	std::filesystem::path l_ref_file_path = f_test_folder_path / ("RefFile" + std::to_string(1) + ".txt");
	std::filesystem::path l_res_file_path = f_test_folder_path / "OutFile.txt";
	const int l_ret_ofs = f_prf_list.PolygonOffset(f_offset,
												   l_out_list,
												   f_arc_approximation_tol
												   );
	if (l_ret_ofs != 0)
	{
		f_message = "Case " + std::to_string(f_case_id) + " failed because offset function failed";
		return false;
	}
	if (!WriteProfilesToTxtFile(l_out_list, l_res_file_path))
	{
		f_message = "Case " + std::to_string(f_case_id) + " failed because it was not possible to write output file";
		std::filesystem::remove(l_res_file_path);
		return false;
	}
	if (!CompareFiles(l_ref_file_path, l_ref_file_path))
	{
		f_message = "Case " + std::to_string(f_case_id) + " failed because output and ref file do not match";
		std::filesystem::remove(l_res_file_path);
		return false;
	}

	std::filesystem::remove(l_res_file_path);

	return true;
}

bool RunTest(const std::string& f_test_name,
			 const std::filesystem::path& f_test_folder_path,
			 std::string& f_message)
{
	ggeomlib::CPolylinesList l_prf_list;
	if (!ReadProfilesFromTxtFile(l_prf_list, f_test_folder_path / "InputCurves.txt"))
	{
		f_message = "Test failed because it was not possible to read input file";
		return false;
	}
	
	const double l_arc_tol = 0.001;

	if (f_test_name == "offset_2_squares_1")
	{
		double l_offset = 3.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 1, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = -3.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 2, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = 5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 3, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = -5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 1, l_arc_tol, f_message))
		{
			return false;
		}
	}
	else if (f_test_name == "offset_one_profiles_two_holes_disappearing_offset_5")
	{
		double l_offset = -5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 1, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = 5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 2, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = -50.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 3, l_arc_tol, f_message))
		{
			return false;
		}
	}
	else if (f_test_name == "offset_profile_with_hole_1")
	{
		double l_offset = -5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 1, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = 5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 2, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = 3.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 3, l_arc_tol, f_message))
		{
			return false;
		}
	}
	else if (f_test_name == "offset_two_holes_overlapping_offset_5")
	{
		double l_offset = 3.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 1, l_arc_tol, f_message))
		{
			return false;
		}
	}
	else if (f_test_name == "offset_two_profiles_one_hole")
	{
		double l_offset = -5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 1, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = 4.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 2, l_arc_tol, f_message))
		{
			return false;
		}
	}
	else if (f_test_name == "offset_two_squares_different_y")
	{
		double l_offset = 4.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 1, l_arc_tol, f_message))
		{
			return false;
		}
		l_offset = 5.0;
		if (!RunSingleCase(l_prf_list, f_test_folder_path, l_offset, 2, l_arc_tol, f_message))
		{
			return false;
		}
	}
	else
	{
		f_message = "No test defined for this folder: " + f_test_name;
		return false;
	}

	return true;
}