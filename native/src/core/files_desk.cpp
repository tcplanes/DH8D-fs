#if !defined(_MSFS_WASM) && !defined(DH8_BRIDGE)   // the bridge exe reads files in bridge/files_net.cpp
#include "core_int.h"
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace dh8 {
void read_file(const char *rel, FileDone done, void *ud) {
  if (!rel || !done) return;
  std::string r(rel);
  if (r.compare(0, 4, "/XP/") == 0) r = "xp/" + r.substr(4);
  for (char &c : r) if (c == '\\') c = '/';
  const char *root = getenv("DH8_PKG_SASL");
  std::string p = std::string(root ? root : "C:/DH8D/DH8D_MSFS/host/build/pkg/html_ui/Pages/VCockpit/Instruments/DH8D/SASL") + "/" + r;
  FILE *f = fopen(p.c_str(), "rb");
  if (!f) { done(r.c_str(), nullptr, 0, ud); return; }
  std::vector<char> b;
  char tmp[65536];
  size_t n;
  while ((n = fread(tmp, 1, sizeof tmp, f)) > 0) b.insert(b.end(), tmp, tmp + n);
  fclose(f);
  size_t len = b.size();
  b.push_back(0);
  done(r.c_str(), b.data(), len, ud);
}
}  // namespace dh8
#endif
