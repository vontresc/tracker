#include <unity.h>
#include <string.h>
#include <string>
#include <vector>
#include "flog.h"
#include "flog_export.h"

using namespace flog;

// In-memory store; can "lose power" by discarding writes after a checkpoint.
struct MemStore : Store {
  std::vector<uint8_t> d;
  bool read(uint32_t off, void* b, size_t n) override {
    if (off + n > d.size()) { memset(b, 0xFF, n); if (off < d.size()) memcpy(b, d.data() + off, d.size() - off); return true; }
    memcpy(b, d.data() + off, n); return true; }
  bool write(uint32_t off, const void* b, size_t n) override {
    if (off + n > d.size()) d.resize(off + n, 0xFF); memcpy(d.data() + off, b, n); return true; }
  bool flush() override { return true; }
  uint32_t size() override { return d.size(); }
  bool truncate(uint32_t n) override { d.resize(n); return true; }
};

struct Rec { uint32_t v; uint8_t pad[12]; };

void setUp() {}
void tearDown() {}

void test_crc16_ccitt_false() {
  const char* s = "123456789";
  TEST_ASSERT_EQUAL_HEX16(0x29B1, crc16((const uint8_t*)s, 9));   // standard check value
}

void test_append_iterate_order() {
  MemStore m; Ring r;
  TEST_ASSERT_TRUE(r.open(&m, sizeof(Rec), 8));
  for (uint32_t i = 1; i <= 5; i++) { Rec x{i, {}}; TEST_ASSERT_TRUE(r.append(&x)); }
  TEST_ASSERT_EQUAL(5, r.count());
  uint32_t it = 0, seq, want = 1; Rec x;
  while (r.next(it, &x, &seq)) { TEST_ASSERT_EQUAL(want, x.v); TEST_ASSERT_EQUAL(want, seq); want++; }
  TEST_ASSERT_EQUAL(6, want);
}

void test_wraparound_keeps_newest() {
  MemStore m; Ring r; r.open(&m, sizeof(Rec), 4);
  for (uint32_t i = 1; i <= 10; i++) { Rec x{i, {}}; r.append(&x); }
  TEST_ASSERT_EQUAL(4, r.count());
  uint32_t it = 0, want = 7; Rec x;
  while (r.next(it, &x)) TEST_ASSERT_EQUAL(want++, x.v);
  TEST_ASSERT_EQUAL(11, want);
  TEST_ASSERT_TRUE(r.last(&x)); TEST_ASSERT_EQUAL(10, x.v);
}

void test_reopen_persists_and_bumps_session() {
  MemStore m;
  { Ring r; r.open(&m, sizeof(Rec), 8); for (uint32_t i = 1; i <= 3; i++) { Rec x{i, {}}; r.append(&x); } r.flush();
    TEST_ASSERT_EQUAL(1, r.session()); }
  Ring r2; TEST_ASSERT_TRUE(r2.open(&m, sizeof(Rec), 8));
  TEST_ASSERT_EQUAL(3, r2.count()); TEST_ASSERT_EQUAL(2, r2.session());
  Rec x{4, {}}; r2.append(&x);
  Rec l; r2.last(&l); TEST_ASSERT_EQUAL(4, l.v);
}

void test_power_loss_recovery() {
  // Write 20 records without flush: header was last written at record 16, so 4 records are past it.
  MemStore m;
  { Ring r; r.open(&m, sizeof(Rec), 64); for (uint32_t i = 1; i <= 20; i++) { Rec x{i, {}}; r.append(&x); } /* no flush */ }
  Ring r2; r2.open(&m, sizeof(Rec), 64);
  TEST_ASSERT_EQUAL(20, r2.count());               // recover() walked the 4 un-headered records
  Rec l; r2.last(&l); TEST_ASSERT_EQUAL(20, l.v);
  TEST_ASSERT_EQUAL(21, r2.nextSeq());
}

void test_corrupt_slot_skipped() {
  MemStore m; Ring r; r.open(&m, sizeof(Rec), 8);
  for (uint32_t i = 1; i <= 4; i++) { Rec x{i, {}}; r.append(&x); }
  m.d[32 + 1 * (4 + sizeof(Rec) + 2) + 6] ^= 0xFF;   // flip a payload byte in slot 1
  uint32_t it = 0, n = 0; Rec x; std::vector<uint32_t> got;
  while (r.next(it, &x)) { got.push_back(x.v); n++; }
  TEST_ASSERT_EQUAL(3, n); TEST_ASSERT_EQUAL(1, got[0]); TEST_ASSERT_EQUAL(3, got[1]);
}

void test_format_change_reformats() {
  MemStore m;
  { Ring r; r.open(&m, sizeof(Rec), 8); Rec x{1, {}}; r.append(&x); r.flush(); }
  Ring r2; r2.open(&m, sizeof(Rec), 16);           // capacity changed -> fresh log
  TEST_ASSERT_EQUAL(0, r2.count());
}

void test_clear() {
  MemStore m; Ring r; r.open(&m, sizeof(Rec), 8);
  for (uint32_t i = 1; i <= 3; i++) { Rec x{i, {}}; r.append(&x); }
  r.clear(); TEST_ASSERT_EQUAL(0, r.count());
  Ring r2; r2.open(&m, sizeof(Rec), 8); TEST_ASSERT_EQUAL(0, r2.count());   // stays cleared after reopen
}

void test_iso_and_gps_time() {
  char b[24];
  isoTime(0, b, sizeof b);          TEST_ASSERT_EQUAL_STRING("1970-01-01T00:00:00Z", b);
  isoTime(1700000000, b, sizeof b); TEST_ASSERT_EQUAL_STRING("2023-11-14T22:13:20Z", b);
  isoTime(1795392000, b, sizeof b); TEST_ASSERT_EQUAL_STRING("2026-11-23T00:00:00Z", b);
  isoTime(951782400, b, sizeof b);  TEST_ASSERT_EQUAL_STRING("2000-02-29T00:00:00Z", b);   // leap day
  TEST_ASSERT_EQUAL_UINT32(1767484782u, gpsToUnix(2400, 0));
  TEST_ASSERT_EQUAL_UINT32(0u, civilToUnix(1970, 1, 1, 0, 0, 0));
  TEST_ASSERT_EQUAL_UINT32(1700000000u, civilToUnix(2023, 11, 14, 22, 13, 20));
  TEST_ASSERT_EQUAL_UINT32(951782400u, civilToUnix(2000, 2, 29, 0, 0, 0));
  TEST_ASSERT_EQUAL_UINT32(1795392000u, civilToUnix(2026, 11, 23, 0, 0, 0));
  TEST_ASSERT_EQUAL_UINT32(0u, civilToUnix(2026, 13, 1, 0, 0, 0));
}

static TlmRec mk(uint16_t id, int32_t lat, int32_t lon, bool fix) {
  TlmRec r{}; r.unixS = 1795392000; r.trackerId = id; r.lat_e7 = lat; r.lon_e7 = lon; r.altMsl_cm = 26050;
  r.flags = fix ? 0x01 : 0; r.battMv = 4100; r.sats = 12; return r;
}

void test_export_csv_kml_gpx() {
  char buf[512]; std::string s;
  Exporter c(Format::Csv); s.assign(buf, c.header(buf, sizeof buf));
  TlmRec a = mk(1, 430909000, -893508000, true);
  size_t n = c.row(a, buf, sizeof buf); s.append(buf, n);
  TEST_ASSERT_TRUE(s.find("2026-11-23T00:00:00Z,0,0001,0,0,1,12,43.0909000,-89.3508000,260.50") != std::string::npos);

  Exporter k(Format::Kml, "t"); s.assign(buf, k.header(buf, sizeof buf));
  s.append(buf, k.row(a, buf, sizeof buf));
  s.append(buf, k.row(mk(1, 0, 0, false), buf, sizeof buf));   // no-fix rows skipped
  s.append(buf, k.row(mk(2, 430910000, -893509000, true), buf, sizeof buf));
  s.append(buf, k.footer(buf, sizeof buf));
  TEST_ASSERT_TRUE(s.find("Tracker 0001") != std::string::npos);
  TEST_ASSERT_TRUE(s.find("Tracker 0002") != std::string::npos);
  TEST_ASSERT_TRUE(s.find("-89.3508000,43.0909000,260.50") != std::string::npos);   // KML is lon,lat,alt
  TEST_ASSERT_TRUE(s.rfind("</kml>") != std::string::npos);
  TEST_ASSERT_EQUAL(2, k.rows());

  Exporter g(Format::Gpx); s.assign(buf, g.header(buf, sizeof buf));
  s.append(buf, g.row(a, buf, sizeof buf)); s.append(buf, g.footer(buf, sizeof buf));
  TEST_ASSERT_TRUE(s.find("<trkpt lat=\"43.0909000\" lon=\"-89.3508000\"><ele>260.50</ele><time>2026-11-23T00:00:00Z</time>") != std::string::npos);
  TEST_ASSERT_TRUE(s.find("</trkseg></trk>") != std::string::npos);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_crc16_ccitt_false);
  RUN_TEST(test_append_iterate_order);
  RUN_TEST(test_wraparound_keeps_newest);
  RUN_TEST(test_reopen_persists_and_bumps_session);
  RUN_TEST(test_power_loss_recovery);
  RUN_TEST(test_corrupt_slot_skipped);
  RUN_TEST(test_format_change_reformats);
  RUN_TEST(test_clear);
  RUN_TEST(test_iso_and_gps_time);
  RUN_TEST(test_export_csv_kml_gpx);
  return UNITY_END();
}
