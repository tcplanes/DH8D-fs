// Registry and text form of the values the systems remember (keep.h). One line per value:
//   k <system>.<name> <n> v1 .. vn          numbers, 17 digits
//   B <system>.<name> <bytes> <hex>         plain data
#include "keep.h"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dh8d {

bool TextOut::room(int need) {
  if (bad) return false;
  if (n + need + 1 <= cap) return true;
  int c = cap ? cap : 1 << 16;
  while (c < n + need + 1) c *= 2;
  char *q = (char *)std::realloc(p, (size_t)c);
  if (!q) { bad = true; return false; }
  p = q; cap = c;
  return true;
}
void TextOut::add(const char *s, int len) { if (len > 0 && room(len)) { std::memcpy(p + n, s, (size_t)len); n += len; p[n] = 0; } }
void TextOut::hex(const void *b, int bytes) {
  static const char HX[] = "0123456789abcdef";
  if (bytes <= 0 || !room(2 * bytes)) return;
  const unsigned char *u = (const unsigned char *)b;
  for (int i = 0; i < bytes; i++) { p[n++] = HX[u[i] >> 4]; p[n++] = HX[u[i] & 15]; }
  p[n] = 0;
}
void TextOut::f(const char *fmt, ...) {
  char b[512];
  va_list a; va_start(a, fmt);
  const int k = std::vsnprintf(b, sizeof b, fmt, a);
  va_end(a);
  add(b, k < (int)sizeof b ? k : (int)sizeof b - 1);
}

namespace {
struct Sec { const char *name; void (*fn)(Keep &); };
Sec SEC[96]; int nsec = 0;
const char *cur = "";                 // system being written or read
TextOut *out = nullptr;
// values read from a slot: names and data one after the other, found by hash
struct Rec { unsigned h; int name, nlen, at, n; bool blob; };
Rec *R = nullptr; int nr = 0, cr = 0;
TextOut names; unsigned char *data = nullptr; int nd = 0, cd = 0;
int found = 0, lost = 0; char lost_names[400];

unsigned hash(const char *s, int n, unsigned h = 2166136261u) { for (int i = 0; i < n; i++) h = (h ^ (unsigned char)s[i]) * 16777619u; return h; }
bool data_room(int need) {
  if (nd + need <= cd) return true;
  int c = cd ? cd : 1 << 16;
  while (c < nd + need) c *= 2;
  unsigned char *q = (unsigned char *)std::realloc(data, (size_t)c);
  if (!q) return false;
  data = q; cd = c;
  return true;
}
const Rec *look(const char *name, int len) {
  char f[96];
  const int k = std::snprintf(f, sizeof f, "%s.%.*s", cur, len, name);
  const unsigned h = hash(f, k);
  for (int i = 0; i < nr; i++) if (R[i].h == h && R[i].nlen == k && !std::memcmp(names.p + R[i].name, f, (size_t)k)) return &R[i];
  if (!std::strcmp(cur, "armed")) return nullptr;
  lost++;
  const int l = (int)std::strlen(lost_names);
  if (l + k + 2 < (int)sizeof lost_names) std::snprintf(lost_names + l, sizeof lost_names - l, "%s%s", l ? " " : "", f);
  return nullptr;
}
int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }
}  // namespace

KeepReg::KeepReg(const char *sec, void (*fn)(Keep &)) { if (nsec < 96) SEC[nsec++] = {sec, fn}; }

bool Keep::block(const char *name, void *p, int bytes) {
  if (save) {
    out->f("B %s.%s %d ", cur, name, bytes); out->hex(p, bytes); out->add("\n", 1);
    return true;
  }
  const Rec *r = look(name, (int)std::strlen(name));
  if (!r) return false;
  if (!r->blob || r->n != bytes) { if (first) dh8::log("slot: %s.%s has another size (%d, now %d), left as it is", cur, name, r->n, bytes); return false; }
  std::memcpy(p, data + r->at, (size_t)bytes);
  found++;
  return true;
}
bool Keep::num(const char *name, int len, double *v, int n) {
  if (save) {
    out->f("k %s.%.*s %d", cur, len, name, n);
    for (int i = 0; i < n; i++) {
      if (v[i] == 0) out->add(" 0", 2);
      else if (v[i] != v[i]) out->add(" nan", 4);
      else out->f(" %.17g", v[i]);
    }
    out->add("\n", 1);
    return true;
  }
  const Rec *r = look(name, len);
  if (!r) return false;
  if (r->blob || r->n != n) { if (first) dh8::log("slot: %s.%.*s has another size (%d, now %d), left as it is", cur, len, name, r->n, n); return false; }
  std::memcpy(v, data + r->at, sizeof(double) * (size_t)n);
  found++;
  return true;
}
bool Keep::num(const char *name, double *v, int n) { return num(name, (int)std::strlen(name), v, n); }
void Keep::lvar(const char *name, int id) { double v = lvg_raw(id); if (num(name, &v, 1) && !save) lvs(id, v); }
void Keep::lvar(const char *name) { lvar(name, lv(name)); }

void keep_save(TextOut &o, bool gnd) {
  Keep k; k.save = true; k.gnd = gnd;
  out = &o;
  for (int i = 0; i < nsec; i++) { cur = SEC[i].name; SEC[i].fn(k); }
  out = nullptr;
}
void keep_clear() { nr = 0; nd = 0; names.n = 0; }
bool keep_line(const char *ln, int len) {
  if (len < 5 || (ln[0] != 'k' && ln[0] != 'B') || ln[1] != ' ') return false;
  const char *e = ln + len, *a = ln + 2, *b = a;
  while (b < e && *b != ' ') b++;
  if (b >= e) return false;
  char *q = nullptr;
  const int n = (int)std::strtol(b + 1, &q, 10);
  if (n < 1 || n > (1 << 22) || q > e) return false;
  if (nr >= cr) { const int c = cr ? cr * 2 : 1024; Rec *x = (Rec *)std::realloc(R, sizeof(Rec) * (size_t)c); if (!x) return false; R = x; cr = c; }
  const bool blob = ln[0] == 'B';
  nd = (nd + 7) & ~7;
  const int bytes = blob ? n : n * (int)sizeof(double);
  if (!data_room(bytes)) return false;
  if (blob) {
    while (q < e && *q == ' ') q++;
    if (e - q < 2 * (long)n) return false;
    for (int i = 0; i < n; i++) {
      const int h = hexv(q[2 * i]), l = hexv(q[2 * i + 1]);
      if (h < 0 || l < 0) return false;
      data[nd + i] = (unsigned char)(h * 16 + l);
    }
  } else {
    for (int i = 0; i < n; i++) {
      char *z = nullptr;
      const double v = std::strtod(q, &z);
      if (z == q || z > e) return false;
      std::memcpy(data + nd + i * (int)sizeof(double), &v, sizeof v);
      q = z;
    }
  }
  Rec &r = R[nr++];
  r.name = names.n; r.nlen = (int)(b - a); r.h = hash(a, r.nlen); r.at = nd; r.n = n; r.blob = blob;
  names.add(a, r.nlen); nd += bytes;
  return !names.bad;
}
int keep_apply(bool at_place, bool gnd, bool first) {
  Keep k; k.at_place = at_place; k.gnd = gnd; k.first = first;
  found = lost = 0; lost_names[0] = 0;   // (a failure without a trigger is not in the slot: no gap)
  for (int i = 0; i < nsec; i++) { cur = SEC[i].name; SEC[i].fn(k); }
  return found;
}
int keep_missing(char *b, int cap) { if (b && cap > 0) std::snprintf(b, (size_t)cap, "%s", lost_names); return lost; }

}  // namespace dh8d
