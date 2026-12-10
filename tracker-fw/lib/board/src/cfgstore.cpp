#include "cfgstore.h"
#if defined(ARDUINO_ARCH_NRF52)
#include <Arduino.h>
#include <nrf_sdm.h>
#include <nrf_soc.h>

namespace cfgstore {

static uint32_t s_seq = 0, s_saves = 0, s_errors = 0;
static int s_active = -1;
static uint32_t s_buf[(sizeof(Header) + kMaxPayload + 3) / 4];   // word-aligned image buffer

static bool sdOn() { uint8_t en = 0; sd_softdevice_is_enabled(&en); return en; }

// SoftDevice flash ops are asynchronous: the result arrives as a SoC event. Rather than hook the event
// dispatcher (owned by Bluefruit), wait until the operation's effect is visible, with a timeout.
static bool waitErased(uint32_t addr) {
  for (int i = 0; i < 400; i++) {
    const uint32_t* p = (const uint32_t*)addr; bool blank = true;
    for (uint32_t w = 0; w < kPageSize / 4; w += 64) if (p[w] != 0xFFFFFFFFu) { blank = false; break; }
    if (blank && p[kPageSize / 4 - 1] == 0xFFFFFFFFu) return true;
    delay(1);
  }
  return false;
}
static bool erasePage(uint32_t addr) {
  if (!sdOn()) {
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Een; while (!NRF_NVMC->READY) {}
    NRF_NVMC->ERASEPAGE = addr;            while (!NRF_NVMC->READY) {}
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren; while (!NRF_NVMC->READY) {}
    return true;
  }
  uint32_t err;
  while ((err = sd_flash_page_erase(addr / kPageSize)) == NRF_ERROR_BUSY) delay(1);
  return err == NRF_SUCCESS && waitErased(addr);
}
static bool program(uint32_t addr, const uint32_t* src, size_t words) {
  if (!sdOn()) {
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen; while (!NRF_NVMC->READY) {}
    for (size_t i = 0; i < words; i++) { ((volatile uint32_t*)addr)[i] = src[i]; while (!NRF_NVMC->READY) {} }
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren; while (!NRF_NVMC->READY) {}
    return true;
  }
  uint32_t err;
  while ((err = sd_flash_write((uint32_t*)addr, src, words)) == NRF_ERROR_BUSY) delay(1);
  if (err != NRF_SUCCESS) return false;
  for (int i = 0; i < 400; i++) { if (!memcmp((const void*)addr, src, words * 4)) return true; delay(1); }
  return false;
}

Info info(uint16_t len, uint16_t version) {
  Info r{};
  r.okA = validate((const uint8_t*)kPageA, len, version, r.seqA);
  r.okB = validate((const uint8_t*)kPageB, len, version, r.seqB);
  r.active = choose(r.okA, r.seqA, r.okB, r.seqB);
  r.saves = s_saves; r.errors = s_errors;
  return r;
}

bool load(void* out, uint16_t len, uint16_t version) {
  if (len > kMaxPayload) return false;
  Info i = info(len, version);
  s_active = i.active;
  if (i.active < 0) { s_seq = 0; return false; }
  uint32_t base = i.active ? kPageB : kPageA;
  s_seq = i.active ? i.seqB : i.seqA;
  memcpy(out, (const uint8_t*)base + sizeof(Header), len);
  return true;
}

bool save(const void* data, uint16_t len, uint16_t version) {
  if (len > kMaxPayload) return false;
  uint32_t target = s_active == 0 ? kPageB : kPageA;   // never touch the page holding the good copy
  size_t n = buildImage(data, len, version, s_seq + 1, (uint8_t*)s_buf);
  bool ok = erasePage(target) && program(target, s_buf, n / 4);
  uint32_t seq;
  ok = ok && validate((const uint8_t*)target, len, version, seq) && seq == s_seq + 1;
  if (!ok) { s_errors++; return false; }
  s_seq = seq; s_active = target == kPageA ? 0 : 1; s_saves++;
  return true;
}

}  // namespace cfgstore
#endif
