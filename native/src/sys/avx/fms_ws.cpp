#include "fms_pg.h"
#include <cstdio>
#include <cstring>

namespace dh8 {
namespace avx {
namespace fms {

// WEBSOCKETS settings: export, hub IP, hub port.
// Stored in work/dh8d_ws.cfg as "enabled ip port". Missing file means export off, 127.0.0.1:8088.

static const char *WS_FILE = "work/dh8d_ws.cfg";
static const char *WS_IP0 = "127.0.0.1";
static const int WS_PORT0 = 8088;

static bool g_ws_on = false;
static char g_ws_ip[16] = "127.0.0.1";
static int g_ws_port = 8088;
static bool g_ws_dirty = false;
static bool g_ws_asked = false;

static bool parse_ip(const char *in, char *out) {
  if (!in) return false;
  while (*in == ' ') in++;
  if (!std::strcmp(in, "localhost") || !std::strcmp(in, "LOCALHOST")) {
    std::strcpy(out, WS_IP0);
    return true;
  }
  int oct[4] = {0, 0, 0, 0};
  const char *p = in;
  for (int i = 0; i < 4; i++) {
    if (*p < '0' || *p > '9') return false;
    int n = 0, d = 0;
    while (*p >= '0' && *p <= '9') {
      n = n * 10 + (*p - '0');
      p++;
      d++;
      if (d > 3 || n > 255) return false;
    }
    oct[i] = n;
    if (i < 3) {
      if (*p != '.') return false;
      p++;
    }
  }
  while (*p == ' ') p++;
  if (*p) return false;
  if (oct[0] == 0 && oct[1] == 0 && oct[2] == 0 && oct[3] == 0) return false;
  std::snprintf(out, 16, "%d.%d.%d.%d", oct[0], oct[1], oct[2], oct[3]);
  return true;
}

static bool parse_port(const char *in, int *out) {
  if (!in || !*in) return false;
  int n = 0, d = 0;
  for (const char *p = in; *p; p++) {
    if (*p < '0' || *p > '9') return false;
    n = n * 10 + (*p - '0');
    if (++d > 5 || n > 65535) return false;
  }
  if (n < 1) return false;
  *out = n;
  return true;
}

static void ws_save() {
  char buf[48];
  const int n = std::snprintf(buf, sizeof buf, "%d %s %d\n", g_ws_on ? 1 : 0, g_ws_ip, g_ws_port);
  if (n > 0) write_file(WS_FILE, buf, (unsigned)n);
}

static void ws_loaded(const char *, const char *data, unsigned len, void *) {
  if (g_ws_dirty || !data || !len) return;
  char tmp[64];
  const unsigned n = len < sizeof tmp - 1 ? len : (unsigned)sizeof tmp - 1;
  std::memcpy(tmp, data, n);
  tmp[n] = 0;
  int on = 0, port = WS_PORT0;
  char ip[20] = {};
  if (std::sscanf(tmp, "%d %19s %d", &on, ip, &port) < 3) return;
  char canon[16];
  if (!parse_ip(ip, canon)) return;
  if (port < 1 || port > 65535) return;
  g_ws_on = on != 0;
  std::strcpy(g_ws_ip, canon);
  g_ws_port = port;
}

void ws_load() {
  if (g_ws_asked) return;
  g_ws_asked = true;
  read_file(WS_FILE, ws_loaded, nullptr);
}

const char *ws_cfg_text() {
  static char b[48];
  std::snprintf(b, sizeof b, "%d %s %d", g_ws_on ? 1 : 0, g_ws_ip, g_ws_port);
  return b;
}

static void ws_build(View &v, int) {
  v.title = "WEBSOCKETS";
  v.nopage = true;
  LB(v, 2, 1, "EXPORT");
  PL(v, 3, g_ws_on ? "ON" : "OFF", g_ws_on ? C_G : C_W);
  LB(v, 4, 1, "IP ADDRESS");
  FLD(v, 5, 1, g_ws_ip, C_W, "ip", 15);
  LB(v, 6, 1, "PORT");
  FLD(v, 7, 1, F("%d", g_ws_port), C_W, "port", 5);
  PR(v, 11, "RETURN");
}

static void ws_lsk(char s, int r, int) {
  if (s == 'L' && r == 1) {
    g_ws_on = !g_ws_on;
    g_ws_dirty = true;
    ws_save();
    flash(g_ws_on ? "EXPORT ON" : "EXPORT OFF");
  } else if (s == 'L' && r == 2) set_cursor("ip");
  else if (s == 'L' && r == 3) set_cursor("port");
  else if (s == 'R' && r == 5) goto_page("MAINT");
}

static int ws_fields(const char *id, int op, const char *b, const char **err) {
  if (streq(id, "ip")) {
    if (op == FE_HAS) return 1;
    if (op == FE_PM) return -1;
    char canon[16];
    if (!parse_ip(b, canon)) { *err = "INVALID ENTRY"; return 0; }
    std::strcpy(g_ws_ip, canon);
    g_ws_dirty = true;
    ws_save();
    return 1;
  }
  if (!streq(id, "port")) return op == FE_HAS ? 0 : -1;
  if (op == FE_HAS) return 1;
  if (op == FE_PM) return -1;
  int port = 0;
  if (!parse_port(b, &port)) { *err = "INVALID ENTRY"; return 0; }
  g_ws_port = port;
  g_ws_dirty = true;
  ws_save();
  return 1;
}

static const Page P_WS = {"WEBSOCKETS", nullptr, ws_build, ws_lsk, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, ws_fields};

void ws_register() {
  pages_register(&P_WS);
  pages_register_3000(&P_WS);
}

}  // namespace fms
}  // namespace avx
}  // namespace dh8

extern "C" __attribute__((export_name("dh8d_ws_cfg"))) const char *dh8d_ws_cfg() {
  return dh8::avx::fms::ws_cfg_text();
}
