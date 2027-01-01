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
  if (SW_NEW() && has(SETTINGS.disp_off)) v.disp_off = (float)SETTINGS.disp_off;
  // software load / restart / 3000 self test / static test
  if (sw_draw_screen(v)) return;
  if (PWR.boot_t < 3) {
    V_put(v, 1, 11, "FMS", C_G);
    V_put(v, 2, 1, acft_type(), C_G);
    static const char *items[6] = {"CPU", "RAM", "DATABASE BANK 1", "CONFIG MODULE", "AUXILIARY", "ARINC"};
    for (int i = 1; i <= 6; i++) {
      V_put(v, 4 + i, 2, items[i - 1], C_G);
      if (PWR.boot_t > 0.4 * i) V_put(v, 4 + i, 19, "PASS", C_G);
    }
    return;
  }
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
  if (UI.dim_inset) sw_dim_build(v);
  fms_relabel(v);   // own sensors / the other FMS numbered from its side
  bool msgs = msg_new_count() > 0;
  if (!UI.err.empty() && !bad_entry()) v.err = fms_label(UI.err.c());   // an invalid entry has no text, its field flashes
  if (sw_title(v, p, msgs, msg_flashing() && !msg_blink_on())) return;
  // title row
  if (!v.notitle) {
    int sub = v.sub_override ? v.sub_override : UI.sub;
    const char *full = (v.n >= 1 && !v.nopage) ? F("%s  %d/%d", v.title.c(), sub, v.n) : v.title.c();
    int c = (24 - slen(full)) / 2 + 1;
    V_put(v, 1, c < 1 ? 1 : c, full, v.title_col ? v.title_col : C_C);
  }
  if (p->menu || p->menu_fn) { int c = msgs ? 19 : 23; V_put(v, 1, c, "M", C_G); v.mbox = c; }
  // MSG: flashes slowly while a message is unread, the off phase dim
  if (msgs) V_put(v, 1, 22, "MSG", (!msg_flashing() || msg_blink_on()) ? C_Y : C_DIMY);
  if (v.mbox) {
    double c = v.mbox;
    V_line(v, c - 0.9, 0.15, c - 0.1, 0.15, C_G, 1.5); V_line(v, c - 0.1, 0.15, c - 0.1, 0.9, C_G, 1.5);
    V_line(v, c - 0.1, 0.9, c - 0.9, 0.9, C_G, 1.5); V_line(v, c - 0.9, 0.9, c - 0.9, 0.15, C_G, 1.5);
  }
}

}  // namespace fms
}  // namespace avx
}  // namespace dh8
