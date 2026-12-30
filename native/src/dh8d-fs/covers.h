#pragma once
#include <string>
#include <vector>
struct NVGcontext;
namespace dh8d {
namespace covers {
struct Set { int slot = 0; std::string name, cov[3], match; };   // cov[i] empty = the set has no such cover; match = lines, already in plain form
const std::vector<Set> &sets();
int matched();                       // the set that belongs to the loaded livery, -1 none
int builtin();                       // cover the livery gets without a set: 7..9 package liveries, 10 grey cloth
bool chosen(int &set, int &opt);     // cover of a set chosen on the tablet and installed
std::string livery_key();            // the loaded livery, plain form without blanks
bool searching();
void search();                       // look for sets again (the tablet page does it when it is opened)
void choose(int set, int opt);       // saves it by its names
void draw(NVGcontext *vg, int w, int h);   // gauge dh8d_cover
}  // namespace covers
}  // namespace dh8d
