#include "nmea_sky.h"
#include <stdlib.h>
#include <string.h>

namespace nav {

static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }

// Talker -> constellation letter. GN (combined) GSA lines carry the system in their last field instead.
static char sysOfTalker(const char* t) {
  if (!strncmp(t, "GP", 2)) return 'G';
  if (!strncmp(t, "GL", 2)) return 'R';
  if (!strncmp(t, "BD", 2) || !strncmp(t, "GB", 2)) return 'B';
  if (!strncmp(t, "GA", 2)) return 'E';
  if (!strncmp(t, "GQ", 2)) return 'Q';
  return 0;
}
// NMEA 4.10 GSA system id: 1 GPS, 2 GLONASS, 3 Galileo, 4 BeiDou, 5 QZSS.
static char sysOfId(int id) { return id == 1 ? 'G' : id == 2 ? 'R' : id == 3 ? 'E' : id == 4 ? 'B' : id == 5 ? 'Q' : 0; }

bool NmeaSky::feed(char c) {
  if (c == '$') { in_ = true; n_ = 0; return false; }
  if (!in_) return false;
  if (c == '\r' || c == '\n') {
    in_ = false;
    buf_[n_] = 0;
    char* star = strchr(buf_, '*');
    if (!star || star - buf_ < 6 || hexv(star[1]) < 0 || hexv(star[2]) < 0) return false;
    uint8_t ck = 0;
    for (char* p = buf_; p < star; p++) ck ^= (uint8_t)*p;
    if (ck != (hexv(star[1]) << 4 | hexv(star[2]))) { if (!strncmp(buf_ + 2, "GSV", 3) || !strncmp(buf_ + 2, "GSA", 3)) bad_++; return false; }
    *star = 0;
    if (strncmp(buf_ + 2, "GSV", 3) && strncmp(buf_ + 2, "GSA", 3)) return false;
    sentence();
    return true;
  }
  if (n_ < sizeof(buf_) - 1) buf_[n_++] = c; else in_ = false;   // overlong: drop
  return false;
}

NmeaSky::Slot* NmeaSky::find(char sys, uint16_t prn, bool create) {
  for (int i = 0; i < count_; i++) if (sat_[i].s.sys == sys && sat_[i].s.prn == prn) return &sat_[i];
  if (!create) return nullptr;
  int k = count_ < kMax ? count_++ : 0;
  if (k == 0 && count_ == kMax) {   // full: reuse the stalest slot
    for (int i = 1; i < kMax; i++) if ((int32_t)(sat_[i].seenMs - sat_[k].seenMs) < 0) k = i;
  }
  sat_[k] = Slot{{sys, prn, 0, 0, false}, now_, 0};
  return &sat_[k];
}

void NmeaSky::sentence() {
  // Split in place on commas (empty fields stay as "").
  char* f[24]; int nf = 0;
  for (char* p = buf_; nf < 24;) { f[nf++] = p; char* q = strchr(p, ','); if (!q) break; *q = 0; p = q + 1; }
  if (!strcmp(f[0] + 2, "GSV")) {
    char sys = sysOfTalker(f[0]);
    if (!sys) return;
    // $xxGSV,total,msg,inView, then 4-field groups: prn,elev,az,snr  (optional trailing signal id)
    for (int i = 4; i + 3 < nf; i += 4) {
      if (!*f[i]) continue;
      int prn = atoi(f[i]);
      if (prn <= 0) continue;
      Slot* s = find(sys, (uint16_t)prn, true);
      if (!s) continue;
      s->s.el = *f[i + 1] ? (int8_t)atoi(f[i + 1]) : (int8_t)-91;
      s->s.cno = *f[i + 3] ? (uint8_t)atoi(f[i + 3]) : 0;
      s->seenMs = now_;
    }
  } else {
    // $xxGSA,mode,fix,prn x12,pdop,hdop,vdop[,sysId]
    char sys = sysOfTalker(f[0]);
    if (nf >= 19 && *f[18]) { char s2 = sysOfId(atoi(f[18])); if (s2) sys = s2; }
    if (!sys) return;
    for (int i = 3; i < 15 && i < nf; i++) {
      if (!*f[i]) continue;
      int prn = atoi(f[i]);
      if (prn <= 0) continue;
      Slot* s = find(sys, (uint16_t)prn, true);
      if (s) s->usedMs = now_;
    }
  }
}

int NmeaSky::list(SkySat* out, int max, uint32_t nowMs, uint32_t maxAgeMs) const {
  int n = 0;
  for (int i = 0; i < count_ && n < max; i++) {
    const Slot& s = sat_[i];
    if (!s.s.cno || nowMs - s.seenMs > maxAgeMs) continue;
    out[n] = s.s;
    out[n].used = s.usedMs && nowMs - s.usedMs <= maxAgeMs;
    n++;
  }
  return n;
}

}  // namespace nav
