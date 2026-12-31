#ifdef _MSFS_WASM
#include <MSFS/MSFS.h>
#include <MSFS/MSFS_CommBus.h>
#ifndef DH8_MSFS2020
#include <MSFS/MSFS_IO.h>
#else
typedef int FsIOFile;   // MSFS 2020: no fsIO API - package files are read with stdio (synchronous, see f_step)
#endif
#include <cstring>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <string>
#include <vector>
#include "core_int.h"
#include "sc_wasm.h"
#include "../sys/clicks/clicks_state.h"

extern "C" const char *dh8d_cdu_state(int unit);
extern "C" const char *dh8d_ws_cfg();

// package folder of the gauge files below html_ui/Pages/VCockpit/Instruments/ (dh8d-fs-native: DH8N, so both packages
// can be installed side by side without their html_ui files overriding each other)
#if defined(DH8_NATIVE_PKG) && !defined(DH8_INSTR_DIR)
#define DH8_INSTR_DIR "DH8D-fs"
#endif
#ifndef DH8_INSTR_DIR
#define DH8_INSTR_DIR "DH8D"
#endif

namespace dh8 {
namespace {
struct FileReq { std::string rel; FileDone done; void *ud; };
std::deque<FileReq> g_fq;
enum FPhase { F_IDLE, F_OPENING, F_OPEN_FAIL, F_READING, F_READ_OK, F_READ_FAIL };
FPhase g_fph = F_IDLE;
unsigned g_ftok = 0;
int g_ftry = 0;          // prefix index
FsIOFile g_fh = 0;
char *g_fbuf = nullptr;
size_t g_fsize = 0;
const char *PRE[] = {"./", "", "/", ".\\", "\\"};   // "./" = package root (the vfs form MSFS accepts)
const int NPRE = 5;
const char *BASE = "html_ui/Pages/VCockpit/Instruments/" DH8_INSTR_DIR "/DATA/";
inline unsigned tok_of(void *ud) { return (unsigned)(uintptr_t)ud; }
#ifdef DH8_MSFS2020
void f_close() { g_fh = 0; }
#else
void f_close() { if (g_fh) { fsIOClose(g_fh); g_fh = 0; } }
void f_read(FsIOFile f, char *, int, int n, void *ud) {
  if (tok_of(ud) != g_ftok || g_fph != F_READING) return;
  g_fph = (n == (int)g_fsize && !fsIOHasError(f)) ? F_READ_OK : F_READ_FAIL;
}
void f_open(FsIOFile f, void *ud) {
  if (tok_of(ud) != g_ftok || g_fph != F_OPENING) { if (f) fsIOClose(f); return; }
  if (!f || fsIOHasError(f) || !fsIOIsOpened(f)) { if (f) fsIOClose(f); g_fh = 0; g_fph = F_OPEN_FAIL; return; }
  g_fh = f;
  g_fsize = (size_t)fsIOGetFileSize(f);
  g_fbuf = (char *)malloc(g_fsize + 1);
  if (!g_fbuf) { g_fph = F_READ_FAIL; return; }
  g_fbuf[g_fsize] = 0;
  if (g_fsize == 0) { g_fph = F_READ_OK; return; }
  g_fph = F_READING;   // set BEFORE fsIORead: its callback may run inside the call
  if (fsIORead(f, g_fbuf, 0, (int)g_fsize, f_read, ud) != FsIOErr_Success && g_fph == F_READING) g_fph = F_READ_FAIL;
}
#endif
void f_done(bool ok) {
  f_close();
  FileReq r = g_fq.front();
  g_fq.pop_front();
  char *buf = g_fbuf; size_t len = g_fsize;
  g_fbuf = nullptr; g_fsize = 0; g_fph = F_IDLE; g_ftry = 0; g_ftok++;
  crumb("file %s %.90s", ok ? "ok" : "MISSING", r.rel.c_str());
  r.done(r.rel.c_str(), ok ? buf : nullptr, ok ? len : 0, r.ud);   // may call read_file (enqueue only)
  free(buf);
}
// one step of the machine; returns false when it has to wait for a callback (or has nothing to do)
bool f_step() {
  if (g_fq.empty()) return false;
  switch (g_fph) {
  case F_IDLE: {
    if (g_ftry >= NPRE) { f_done(false); return true; }
    std::string p = std::string(PRE[g_ftry]) + BASE + g_fq.front().rel;
    g_ftok++;
#ifdef DH8_MSFS2020
    FILE *f = fopen(p.c_str(), "rb");
    if (!f) { g_ftry++; return true; }
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    g_fsize = sz > 0 ? (size_t)sz : 0;
    g_fbuf = (char *)malloc(g_fsize + 1);
    if (!g_fbuf) { fclose(f); g_fph = F_READ_FAIL; return true; }
    g_fbuf[g_fsize] = 0;
    g_fph = fread(g_fbuf, 1, g_fsize, f) == g_fsize ? F_READ_OK : F_READ_FAIL;
    fclose(f);
    return true;
#else
    g_fph = F_OPENING;   // set BEFORE fsIOOpen: its callback may run inside the call
    FsIOFile h = fsIOOpen(p.c_str(), FsIOOpenFlag_RDONLY, f_open, (void *)(uintptr_t)g_ftok);
    if (h == FS_IO_ERROR_FILE && g_fph == F_OPENING) { g_fph = F_IDLE; g_ftry++; }
    return true;
#endif
  }
  case F_OPEN_FAIL: g_fph = F_IDLE; g_ftry++; return true;
  case F_READ_OK: f_done(true); return true;
  case F_READ_FAIL: free(g_fbuf); g_fbuf = nullptr; g_fsize = 0; f_close(); f_done(false); return true;
  default: return false;   // F_OPENING / F_READING: wait for the callback
  }
}
struct CovReq { std::string rel; FileDone done; void *ud; unsigned tok; bool sent; double t; size_t got; std::string data; };
std::deque<CovReq> g_cq;
bool g_creg = false, g_cready = false, g_cdead = false;
double g_cwait = 0, g_cping = 0, g_clast = 0;
unsigned g_ctok = 0;
int g_cres = 0;
const size_t COV_MAX = 6u << 20;
int b64v(char c) { return c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : c >= '0' && c <= '9' ? c - '0' + 52 : c == '+' ? 62 : c == '/' ? 63 : -1; }
void cov_msg(const char *buf, unsigned size, void *) {   // only stores; done() runs from files_poll()
  if (!buf || !size) return;
  char h[48]; const unsigned hn = size < sizeof h - 1 ? size : (unsigned)sizeof h - 1;
  std::memcpy(h, buf, hn); h[hn] = 0;
  unsigned tok = 0; long first = 0, total = 0; int n = 0;
  if (std::sscanf(h, "%u %ld %ld%n", &tok, &first, &total, &n) < 3 || !n) return;
  g_cready = true;
  if (!tok || g_cq.empty()) return;
  CovReq &r = g_cq.front();
  if (r.tok != tok || !r.sent || g_cres) return;
  if (total <= 0 || (size_t)total > COV_MAX || first < 0 || first >= total) { g_cres = -1; return; }
  r.t = wsc::now_ms();
  if (r.data.size() != (size_t)total) { r.data.assign((size_t)total, 0); r.got = 0; }
  size_t at = (size_t)first; unsigned acc = 0; int bits = 0;
  for (unsigned i = (unsigned)n + 1; i < size; i++) {
    const int v = b64v(buf[i]); if (v < 0) break;
    acc = (acc << 6) | (unsigned)v; bits += 6;
    if (bits >= 8) { bits -= 8; if (at >= (size_t)total) break; r.data[at++] = (char)((acc >> bits) & 255); r.got++; }
  }
  if (r.got >= (size_t)total) g_cres = 1;
}
void cov_send(unsigned tok, const char *what) {
  char m[96]; const int n = std::snprintf(m, sizeof m, "%u %s", tok, what);
  if (n > 0 && n < (int)sizeof m) fsCommBusCall("DH8D_COV_GET", m, (unsigned)n + 1, FsCommBusBroadcast_JS);
}
void cov_poll() {
  if (g_cq.empty()) return;
  const double t = wsc::now_ms(), d = t - g_clast; g_clast = t;
  if (!g_creg) { g_creg = true; fsCommBusRegister("DH8D_COV_DATA", cov_msg, nullptr); }
  if (!g_cready && !g_cdead) {                   // the page may start later than the module: ask once a second, give up after two minutes of running time
    g_cwait += d < 100 ? d : 100;
    if (t - g_cping > 1000) { g_cping = t; cov_send(0, "hello"); }
    if (g_cwait > 120000) { g_cdead = true; crumb("cover bridge: no answer from the page"); }
    return;
  }
  CovReq &r = g_cq.front();
  if (g_cready && !r.sent) { r.tok = ++g_ctok; r.sent = true; r.t = t; g_cres = 0; cov_send(r.tok, r.rel.c_str() + 4); return; }
  if (g_cready && !g_cres && t - r.t < 8000) return;
  CovReq q = std::move(g_cq.front()); g_cq.pop_front();
  const bool ok = g_cres == 1; g_cres = 0;
  if (ok) q.data.push_back(0);                   // readers may rely on the end mark
  if (ok) crumb("cover file ok %.60s", q.rel.c_str() + 4);
  q.done(q.rel.c_str(), ok ? q.data.data() : nullptr, ok ? q.data.size() - 1 : 0, q.ud);
}
struct MemReq { std::string rel; FileDone done; void *ud; };
std::vector<MemReq> g_navwait, g_workq;
void deliver(const MemReq &r, const char *data, size_t len) { r.done(r.rel.c_str(), data, data ? len : 0, r.ud); }
void mem_poll() {
  if (!g_workq.empty()) {
    std::vector<MemReq> q; q.swap(g_workq);
    for (const MemReq &r : q) {
      std::string p = "\\work\\" + r.rel.substr(5);
      FILE *f = fopen(p.c_str(), "rb");
      if (!f) { p = "work/" + r.rel.substr(5); f = fopen(p.c_str(), "rb"); }
      if (!f) { deliver(r, nullptr, 0); continue; }
      std::string s; char b[8192]; size_t n;
      while ((n = fread(b, 1, sizeof b, f)) > 0) s.append(b, n);
      fclose(f);
      deliver(r, s.c_str(), s.size());
    }
  }
  if (!g_navwait.empty()) {
    std::vector<MemReq> still, ready;
    std::vector<std::string> data;
    std::vector<int> ok;
    for (MemReq &r : g_navwait) {
      std::string d;
      int st = wsc::nav_resolve(r.rel, &d);
      if (!st) { still.push_back(r); continue; }
      ready.push_back(r); ok.push_back(st == 1); data.push_back(std::move(d));   // std::string: NUL-terminated, no copy
    }
    g_navwait.swap(still);
    for (size_t i = 0; i < ready.size(); i++) deliver(ready[i], ok[i] ? data[i].c_str() : nullptr, ok[i] ? data[i].size() : 0);
  }
}
}  // namespace

namespace plat {
bool g_cdu_reg = false;
void cdu_get(const char *buf, unsigned size, void *) {
  int unit = 1;
  if (buf && size) {
    const char c = buf[0];
    if (c == '2') unit = 2;
  }
  const char *state = dh8d_cdu_state(unit);
  if (!state) return;
  char out[4 + 256 + 2 * 11 * 24 * 3 + 64];
  const int n = std::snprintf(out, sizeof out, "%d\n%s", unit, state);
  if (n > 0 && n < (int)sizeof out) fsCommBusCall("DH8D_CDU_STATE", out, (unsigned)n + 1, FsCommBusBroadcast_JS);
}
void cdu_key(const char *buf, unsigned size, void *) {
  if (!buf || size < 3) return;
  char msg[24];
  const unsigned n = size < sizeof msg - 1 ? size : (unsigned)sizeof msg - 1;
  std::memcpy(msg, buf, n); msg[n] = 0;
  int unit = 0; char name[12] = {};
  if (std::sscanf(msg, "%d %11s", &unit, name) != 2) return;
  dh8::clicks::fms_key_inject(unit, name);
}
void cdu_cfg(const char *, unsigned, void *) {
  const char *cfg = dh8d_ws_cfg();
  if (!cfg) return;
  const unsigned n = (unsigned)std::strlen(cfg);
  fsCommBusCall("DH8D_CDU_CFG_STATE", cfg, n + 1, FsCommBusBroadcast_JS);
}
void cdu_poll() {
  if (g_cdu_reg) return;
  g_cdu_reg = true;
  fsCommBusRegister("DH8D_CDU_GET", cdu_get, nullptr);
  fsCommBusRegister("DH8D_CDU_KEY", cdu_key, nullptr);
  fsCommBusRegister("DH8D_CDU_CFG", cdu_cfg, nullptr);
}

void files_poll() {
  static const bool nofiles = flag("nofiles");
  mem_poll();
  cov_poll();
  cdu_poll();
  if (!nofiles) for (int guard = 0; guard < 64 && f_step(); guard++) {}
}
}  // namespace plat

void read_file(const char *rel, FileDone done, void *ud) {
  if (!rel || !done) return;
  std::string r(rel);
  if (r.compare(0, 4, "/XP/") == 0) r = "xp/" + r.substr(4);   // absolute paths of the packaged xp tree
  for (char &c : r) if (c == 92) c = '/';
  if (r.compare(0, 4, "nav/") == 0) { g_navwait.push_back({r, done, ud}); return; }
  if (r.compare(0, 5, "work/") == 0) { g_workq.push_back({r, done, ud}); return; }
  if (r.compare(0, 4, "cov/") == 0) { g_cq.push_back({r, done, ud, 0, false, 0, 0, std::string()}); return; }
  g_fq.push_back({r, done, ud});   // started by files_poll() from the update callback
}
}  // namespace dh8
#endif  // _MSFS_WASM
