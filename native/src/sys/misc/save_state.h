#pragma once
namespace dh8 {
namespace misc {
struct SaveRead { const char *path; char op; double v; };   // op '*' value*v, '/' value/v, 'n' 1-value
struct SaveRow {
  const char *key;
  const char *wpath; double wmul; int wkind;                 // write: value*wmul; kind 1 floor(), 2 floor(+0.5)
  SaveRead r[2];                                             // read: set(path, op(value)) (1-2 targets)
};
extern const SaveRow kSaveRows[];
extern const int kSaveRowN;
}  // namespace misc
}  // namespace dh8
