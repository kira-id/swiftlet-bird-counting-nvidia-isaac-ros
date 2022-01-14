/*
The utils that can be used for multiple components.
*/

#pragma once

#include <iostream>
#include <boost/filesystem.hpp>
#include <vector>
#include <map>
#include <cmath>
#include <set>
#include <algorithm>
#include <iterator>
#include <thread>

#include "common_definitions.hpp"

/*
Calculate the size of the files in the directory `path`. And return the size in megabytes.
*/
double count_directory_size(std::string path);

float calc_distance(
  std::vector<float> feature_one, std::vector<float> feature_two);

float calc_distance(
  float point_one_x, float point_one_y, float point_two_x, float point_two_y);
