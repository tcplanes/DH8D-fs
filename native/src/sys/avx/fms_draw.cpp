#include "fms_pg.h"

namespace dh8 {
namespace avx {
namespace fms {

bool msg_flashing() { for (int i = 0; i < CUR->nmsgs; i++) if (CUR->msgs[i].new_) return true; return false; }
bool msg_blink_on() { return std::fmod(os_clock(), 3.0) < 2.2; }

const char *nav_status_short() {
  if (LN.mode == "HOLD") return "HOLDING";
  if (LN.mode == "HDG") return F("HDG %03d", (int)std::floor(nz(LN.hdg_sel)));
  if (LN.dr) return "UNLINKED";
  if (LN.appr == 2) return "APPR";
  if (VN.active && VN.mode == "DESCENT") return "VNAV PATH";
  return nullptr;
}

void build_cdu_view(View &v) {
  v.clear();
  if (!PWR.on) return;
  v.on = true;
  // 3000 DISPLAY window: the whole display shifted up / down by up to half a character
  if (has(SETTINGS.disp_off)) v.disp_off = (float)SETTINGS.disp_off;
  // restart / self test / static test
  if (sw_draw_screen(v)) return;
  if (fms_xfr_active()) {
    // sending unit left, receiving unit right, joined by a dashed line (the frames: scr_fms_cdu draw_xfill)
    V_put(v, 3, 5, "CROSSFILL RECEIVE", C_W); V_put(v, 5, 8, "IN PROGRESS", C_W);
    V_put(v, 9, 5, "FMS", C_W); V_put(v, 9, 9, "---------", C_W); V_put(v, 9, 19, "FMS", C_W);
    v.special = VS_XFILL_UNITS;
    return;
  }
  const Page *p = page_find(UI.page.c());
  if (!p) return;
  v.n = p->n ? p->n() : 1;
  v.title = UI.page.c();
  p->build(v, UI.sub);
  if (UI.sub > v.n) UI.sub = v.n;
  sw_post_build(v, p);
  if (UI.dim_inset) s2_dim_build(v);
  fms_relabel(v);   // own sensors / the other FMS numbered from its side
  bool msgs = msg_new_count() > 0;
  if (!UI.err.empty() && !bad_entry()) v.err = fms_label(UI.err.c());   // an invalid entry has no text, its field flashes
  sw_title(v, p, msgs, msg_flashing() && !msg_blink_on());
}

}  // namespace fms
}  // namespace avx
}  // namespace dh8
