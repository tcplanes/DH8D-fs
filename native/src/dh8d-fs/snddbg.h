#pragma once
namespace dh8d {
namespace sdbg {
double loopv(int lv_id, double v);           // gain of a loop (0 .. 1) -> with the volume of its entry and the test play; remembers the level
void shotv(int lv_id, int ev, double g = 1);               // an event of an index channel, or a counter (ev 0), is being written: volume of the channel, "playing" mark
// tablet
int count();
int cats(); const char *cat_name(int c);
const char *key(int i); const char *name(int i); const char *file(int i); int cat(int i); int view(int i);   // view: 1 inside, 2 outside, 3 both
bool can_play(int i);                        // false: played by the simulator itself (touchdown)
bool is_loop(int i);
double level(int i);                         // 0 .. 1 while it plays (loops: gain, one-shots: 1 for 1.5 s), 0 = silent
double heard_ago(int i);                     // s since it was last heard (1e9: never)
bool mode(); void set_mode(bool on);
double gain(int i); void set_gain(int i, double g);
bool muted(int i); void set_mute(int i, bool m);
void play(int i);                            // loops: 5 s at full level (again = stop), one-shots: once
bool playing_test(int i);
void reset();
int changed();                               // entries with a mute or another volume than 100 %
void save();
}  // namespace sdbg
}  // namespace dh8d
