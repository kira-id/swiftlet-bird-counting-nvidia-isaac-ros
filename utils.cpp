#include "utils.hpp"

using namespace std;

double count_directory_size(std::string path) {
  double size = 0;

  for(boost::filesystem::recursive_directory_iterator it(path);
      it != boost::filesystem::recursive_directory_iterator();
      ++it) {   
    if(!boost::filesystem::is_directory(*it))
      size += (double) boost::filesystem::file_size(*it) / 1e6;
  }   
  
  return size;
}

float calc_distance(
  vector<float> feature_one, vector<float> feature_two) {
  float dist = 0;
  for (uint i = 0; i < feature_one.size(); ++i) {
    dist += pow((feature_one[i] - feature_two[i]), 2);
  }
  return (sqrt(dist));
}

float calc_distance(
  float point_one_x, float point_one_y, float point_two_x, float point_two_y) {
  float distance = pow(point_one_x - point_two_x, 2) + pow(point_one_y - point_two_y, 2);
  return (sqrt(distance));
}

