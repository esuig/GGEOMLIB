cmake_minimum_required(VERSION 3.20)

project(TESTS LANGUAGES CXX)

# Create the executable
add_executable(TESTS
			   TESTS.cpp
			   RunTest.cpp
			   RunTest.h)

target_compile_features(TESTS PRIVATE cxx_std_17)
target_compile_definitions(TESTS PRIVATE PUBLIC_TESTS)
target_compile_definitions(TESTS PRIVATE NOMINMAX)