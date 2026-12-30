#pragma once
namespace dh8 {
namespace misc {
double loading_screen_progress();      // 0..1 progress bar
int loading_screen_fact_slot();
void loading_screen_skip();            // click / ESC: start the 0.7 s fade
}  // namespace misc
}  // namespace dh8
