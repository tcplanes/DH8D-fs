// The FMS part of an aircraft state slot (fms_slot.cpp)
#pragma once
#include "../../dh8d-fs/keep.h"
namespace dh8 {
namespace avx {
namespace fms {
void slot_save(dh8d::TextOut &o);
void slot_begin();                                   // before the lines of a slot are read
bool slot_line(const char *ln, int len);
bool slot_complete();                                // both computers read, same data layout
void slot_apply(bool here, bool first);  // put back (every frame while the slot is being loaded)
}  // namespace fms
}  // namespace avx
}  // namespace dh8
