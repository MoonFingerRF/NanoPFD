// ============================================================================
//  verify_format.cpp — ADVERSARIAL verification of PackRLE.h (format + codec).
//
//  Goal: REFUTE, if possible,
//   (a) the worst-case bound  encoded bytes <= PRLE_STRIDE(w)  for EVERY input
//       (including garbage nibble 0xF in flat input — must at least not
//       overflow the fixed slot),
//   (b) nibble-alignment correctness (escape tokens at odd nibble offsets,
//       literal tails crossing byte boundaries, the odd-W pad nibble),
//   (c) decoder safety (truncation, N==0, N overrun, escape+0xF, reads past
//       nb, writes past the output).
//
//  Instrumentation: every encode target and decode target is a HEAP buffer of
//  EXACTLY the permitted size, compiled with -fsanitize=address,undefined and
//  -fno-sanitize-recover=all — any 1-byte overflow / over-read / misaligned
//  32-bit load aborts the run. Line base pointers are additionally offset by
//  0..3 bytes to force the encoder through its byte-step-to-alignment path.
// ============================================================================
#include "PackRLE.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <random>

static int g_fail = 0;
static long g_checks = 0;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fail++; \
  printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static std::mt19937 rng(0xC0FFEE);

// Shared LUTs for the lut8/lut32 decoders (deterministic pseudo-random, and
// chosen so no lut8 entry equals the 0xFF sentinel used to detect unwritten px).
static uint8_t  gLut8[16];
static uint32_t gLut32[256];
static void init_luts() {
  for (int i = 0; i < 16; i++)  gLut8[i]  = (uint8_t)(0x11 * i + 3);   // never 0xFF
  std::mt19937 r(0xBEEF);
  for (int i = 0; i < 256; i++) gLut32[i] = r();
}

// ---- helpers ----------------------------------------------------------------
// Pack pixels -> flat packed4 into an EXACT-stride heap buffer at alignment
// offset `off` (0..3). padNib is the garbage value planted in an odd-W pad
// nibble — the encoder must never read it as a pixel.
struct FlatBuf {
  uint8_t *base; uint8_t *p; int w;
  FlatBuf(const uint8_t *px, int w_, int off, uint8_t padNib) : w(w_) {
    size_t st = (size_t)PRLE_STRIDE(w);
    base = (uint8_t *)malloc(st + (size_t)off);
    p = base + off;
    memset(p, 0, st);
    for (int i = 0; i < w; i++) p[i >> 1] |= (uint8_t)((i & 1) ? (px[i] & 0xF) : (px[i] << 4));
    if (w & 1) p[w >> 1] |= (uint8_t)(padNib & 0xF);   // adversarial pad garbage
  }
  ~FlatBuf() { free(base); }
};

// Reference expansions.
static void ref_lut8(const uint8_t *px, int w, uint8_t *out) {
  for (int i = 0; i < w; i++) out[i] = gLut8[px[i]];
}
static void ref_lut32(const uint8_t *px, int w, uint32_t *out) {
  for (int i = 0; i < w; i += 2) {
    uint8_t b = (uint8_t)(px[i] << 4);
    if (i + 1 < w) b |= px[i + 1];                    // odd-W pad low nibble = 0
    out[i >> 1] = gLut32[b];
  }
}

// Full roundtrip battery for one pixel line: encode (exact slot, ASan-guarded),
// bound check, decode_flat/lut8/lut32 into exact outputs vs reference, plus
// truncation sweep (every nb < el must fail) and trailing-garbage tolerance.
static void attack_line(const uint8_t *px, int w, const char *tag, bool sweep_trunc = true) {
  for (int off = 0; off < 4; off++) {
    FlatBuf in(px, w, off, 0xF);                       // garbage pad nibble
    size_t st = (size_t)PRLE_STRIDE(w);
    uint8_t *enc = (uint8_t *)malloc(st ? st : 1);     // EXACT slot: overflow => ASan abort
    memset(enc, 0xAA, st ? st : 1);
    size_t el = prle_encode_flat(in.p, w, enc);
    CHECK(el <= st, "[%s] w=%d off=%d: encoded %zu > stride %zu (BOUND BROKEN)",
          tag, w, off, el, st);

    // decode_flat -> exact stride buffer; compare PIXELS (pad decodes as 0 by spec)
    uint8_t *df = (uint8_t *)malloc(st ? st : 1);
    memset(df, 0x5A, st ? st : 1);
    bool ok = prle_decode_flat(enc, el, w, df);
    CHECK(ok, "[%s] w=%d off=%d: decode_flat rejected own encoder output", tag, w, off);
    if (ok) {
      for (int i = 0; i < w; i++) {
        uint8_t got = (uint8_t)((i & 1) ? (df[i >> 1] & 0xF) : (df[i >> 1] >> 4));
        CHECK(got == px[i], "[%s] w=%d off=%d px%d: got %X want %X", tag, w, off, i, got, px[i]);
        if (got != px[i]) break;
      }
      if (w & 1)
        CHECK((df[w >> 1] & 0xF) == 0, "[%s] w=%d: decoded pad nibble != 0", tag, w);
    }

    // decode_lut8 -> exact w bytes
    uint8_t *d8 = (uint8_t *)malloc(w ? (size_t)w : 1);
    memset(d8, 0xFF, w ? (size_t)w : 1);               // sentinel not in gLut8
    std::vector<uint8_t> r8((size_t)w ? (size_t)w : 1);
    ref_lut8(px, w, r8.data());
    ok = prle_decode_lut8(enc, el, w, d8, gLut8);
    CHECK(ok, "[%s] w=%d: decode_lut8 rejected valid stream", tag, w);
    if (ok) CHECK(memcmp(d8, r8.data(), (size_t)w) == 0, "[%s] w=%d: lut8 mismatch", tag, w);

    // decode_lut32 -> exact ceil(w/2) words (incl. odd-W pad word)
    size_t nw = (size_t)((w + 1) / 2);
    uint32_t *d32 = (uint32_t *)malloc((nw ? nw : 1) * 4);
    memset(d32, 0xEE, (nw ? nw : 1) * 4);
    std::vector<uint32_t> r32(nw ? nw : 1);
    ref_lut32(px, w, r32.data());
    ok = prle_decode_lut32(enc, el, w, d32, gLut32);
    CHECK(ok, "[%s] w=%d: decode_lut32 rejected valid stream", tag, w);
    if (ok) CHECK(memcmp(d32, r32.data(), nw * 4) == 0,
                  "[%s] w=%d: lut32 mismatch (incl pad word)", tag, w);

    if (off == 0 && w > 0) {
      // TRUNCATION: every prefix shorter than el must be rejected by all three.
      if (sweep_trunc) {
        for (size_t nb = 0; nb < el; nb++) {
          CHECK(!prle_decode_flat (enc, nb, w, df),        "[%s] w=%d: flat accepted truncation nb=%zu", tag, w, nb);
          CHECK(!prle_decode_lut8 (enc, nb, w, d8, gLut8), "[%s] w=%d: lut8 accepted truncation nb=%zu", tag, w, nb);
          CHECK(!prle_decode_lut32(enc, nb, w, d32, gLut32),"[%s] w=%d: lut32 accepted truncation nb=%zu", tag, w, nb);
        }
      }
      // TRAILING GARBAGE: nb larger than needed (slot-sized, 0xFF filled tail)
      // must still decode and match — decoder stops at W pixels.
      if (el < st) {
        uint8_t *slot = (uint8_t *)malloc(st);
        memset(slot, 0xFF, st);                        // 0xFF tail = escape nibbles
        memcpy(slot, enc, el);
        bool ok2 = prle_decode_flat(slot, st, w, df);
        CHECK(ok2, "[%s] w=%d: decode failed with trailing garbage past W", tag, w);
        if (ok2)
          for (int i = 0; i < w; i++) {
            uint8_t got = (uint8_t)((i & 1) ? (df[i >> 1] & 0xF) : (df[i >> 1] >> 4));
            CHECK(got == px[i], "[%s] trailing-garbage decode wrong at px%d", tag, i);
            if (got != px[i]) break;
          }
        free(slot);
      }
    }
    free(enc); free(df); free(d8); free(d32);
  }
}

// ---- (a) bound attacks -------------------------------------------------------
static void attacks_bound() {
  std::vector<uint8_t> px(8192);

  // width 1, every color
  for (int c = 0; c <= 14; c++) { px[0] = (uint8_t)c; attack_line(px.data(), 1, "w1"); }

  // alternating 2-color, all widths 1..130 (odd+even), plus panel widths
  for (int w : {2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,31,32,33,63,64,65,127,128,129,
                449,450,479,480,599,600,639,640}) {
    for (int i = 0; i < w; i++) px[(size_t)i] = (uint8_t)((i & 1) ? 7 : 0);
    attack_line(px.data(), w, "alternating", w <= 65);
  }

  // runs of EXACTLY 5 / 6 / 7 at line START, END, MIDDLE, embedded in alternating noise
  for (int rl : {5, 6, 7}) {
    for (int w : {rl, rl + 1, rl + 2, 2 * rl, 2 * rl + 1, 33, 34, 480, 481}) {
      if (w < rl) continue;
      // start
      for (int i = 0; i < w; i++) px[(size_t)i] = (i < rl) ? 9 : (uint8_t)((i & 1) ? 3 : 4);
      attack_line(px.data(), w, "runN@start", w <= 40);
      // end
      for (int i = 0; i < w; i++) px[(size_t)i] = (i >= w - rl) ? 9 : (uint8_t)((i & 1) ? 3 : 4);
      attack_line(px.data(), w, "runN@end", w <= 40);
      // middle (offset chosen to land the escape token at an ODD nibble)
      if (w >= rl + 3) {
        int s = 1 + ((w - rl) / 2 & ~1);               // odd start? s=1 base keeps token odd-ish
        for (int i = 0; i < w; i++)
          px[(size_t)i] = (i >= s && i < s + rl) ? 9 : (uint8_t)((i & 1) ? 3 : 4);
        attack_line(px.data(), w, "runN@mid", w <= 40);
      }
    }
  }

  // periodic blocks of exactly 5 (all-literal, nn == w exactly => enc == stride)
  for (int w : {480, 481, 640}) {
    for (int i = 0; i < w; i++) px[(size_t)i] = (uint8_t)((i / 5) % 15);
    attack_line(px.data(), w, "blocks5", false);
  }

  // solid lines incl. > PRLE_MAX_RUN (token split path): 4095/4096/4100/8190
  for (int w : {5, 6, 7, 480, 639, 640, 4095, 4096, 4100, 8190}) {
    for (int i = 0; i < w; i++) px[(size_t)i] = 11;
    attack_line(px.data(), w, "solid", w <= 16);
  }
  // 4095-run then alternating tail (split boundary interacting with literals)
  {
    int w = 4103;
    for (int i = 0; i < w; i++) px[(size_t)i] = (i < 4097) ? 2 : (uint8_t)((i & 1) ? 1 : 0);
    attack_line(px.data(), w, "maxrun+tail", false);
  }

  // single differing pixel at EVERY position of a solid line (byte-boundary /
  // half-byte-tail edge cases in the flat scanner), several widths incl odd
  for (int w : {8, 9, 12, 13, 16, 17}) {
    for (int p = 0; p < w; p++) {
      for (int i = 0; i < w; i++) px[(size_t)i] = 6;
      px[(size_t)p] = 2;
      attack_line(px.data(), w, "1-diff", true);
    }
  }

  // random 15-color fuzz, widths 1..640
  {
    std::uniform_int_distribution<int> dc(0, 14), dw(1, 640);
    for (int it = 0; it < 4000; it++) {
      int w = dw(rng);
      // mixture: pure noise / span-noise mix
      if (it & 1) {
        int i = 0;
        while (i < w) {
          int len = 1 + (int)(rng() % 40);
          if (len > w - i) len = w - i;
          uint8_t c = (uint8_t)dc(rng);
          for (int t = 0; t < len; t++) px[(size_t)(i + t)] = c;
          i += len;
        }
      } else {
        for (int i = 0; i < w; i++) px[(size_t)i] = (uint8_t)dc(rng);
      }
      attack_line(px.data(), w, "fuzz", false);
    }
  }

  // exhaustive 2-color, w=1..14 (covers every run/boundary phase pattern)
  for (int w = 1; w <= 14; w++) {
    for (uint32_t m = 0; m < (1u << w); m++) {
      for (int i = 0; i < w; i++) px[(size_t)i] = (m >> i) & 1 ? 7 : 0;
      attack_line(px.data(), w, "exh2", false);
    }
  }
  // exhaustive 3-color, w=1..8
  for (int w = 1; w <= 8; w++) {
    int total = 1; for (int i = 0; i < w; i++) total *= 3;
    for (int m = 0; m < total; m++) {
      int v = m;
      for (int i = 0; i < w; i++) { px[(size_t)i] = (uint8_t)(v % 3 * 5); v /= 3; }
      attack_line(px.data(), w, "exh3", false);
    }
  }
}

// ---- (a') garbage-in: nibble 0xF in flat input --------------------------------
// The encoder is allowed to produce a semantically-garbage stream, but it must
// NOT overflow the exact-stride slot (ASan) and its returned size must obey the
// bound. Decoding the garbage stream must be memory-safe (may return false or
// wrong pixels — both acceptable).
static void attacks_garbage_0xF() {
  std::vector<uint8_t> px(1024);
  std::uniform_int_distribution<int> dc(0, 15), dw(1, 640);   // 0xF included!
  for (int it = 0; it < 3000; it++) {
    int w = dw(rng);
    for (int i = 0; i < w; i++) px[(size_t)i] = (uint8_t)dc(rng);
    // deterministic worst shapes on some iterations
    if (it % 7 == 0) for (int i = 0; i < w; i++) px[(size_t)i] = 0xF;                 // all-0xF
    if (it % 7 == 1) for (int i = 0; i < w; i++) px[(size_t)i] = (i & 1) ? 0xF : 0x0; // F alternating
    if (it % 7 == 2) for (int i = 0; i < w; i++) px[(size_t)i] = (i % 5) ? 0x1 : 0xF; // short F runs
    FlatBuf in(px.data(), w, (int)(rng() & 3), 0xF);
    size_t st = (size_t)PRLE_STRIDE(w);
    uint8_t *enc = (uint8_t *)malloc(st);              // EXACT slot
    size_t el = prle_encode_flat(in.p, w, enc);
    CHECK(el <= st, "garbage-0xF w=%d: encoded %zu > stride %zu (SLOT OVERFLOW)", w, el, st);
    // memory-safety-only decode of the garbage stream
    uint8_t *df = (uint8_t *)malloc(st);
    uint8_t *d8 = (uint8_t *)malloc((size_t)w);
    uint32_t *d32 = (uint32_t *)malloc((size_t)((w + 1) / 2) * 4);
    (void)prle_decode_flat (enc, el, w, df);
    (void)prle_decode_lut8 (enc, el, w, d8, gLut8);
    (void)prle_decode_lut32(enc, el, w, d32, gLut32);
    // an all-0xF line of length >= MIN_RUN encodes an escape+c==0xF token: the
    // spec REQUIRES decoders to reject that.
    if (it % 7 == 0 && w >= PRLE_MIN_RUN)
      CHECK(!prle_decode_flat(enc, el, w, df), "escape+0xF token accepted (w=%d)", w);
    free(enc); free(df); free(d8); free(d32);
  }
}

// ---- (b) hand-built nibble-alignment streams ----------------------------------
static void attacks_alignment() {
  // token at ODD nibble offset: literal 0x3, then escape run c=9 N=6, w=7.
  // nibbles: 3 F 9 0 0 6  -> bytes 0x3F 0x90 0x06
  {
    uint8_t enc[] = {0x3F, 0x90, 0x06};
    uint8_t want[7] = {3,9,9,9,9,9,9};
    uint8_t df[4]; memset(df, 0xAA, 4);
    CHECK(prle_decode_flat(enc, sizeof enc, 7, df), "odd-offset token rejected");
    for (int i = 0; i < 7; i++) {
      uint8_t got = (uint8_t)((i & 1) ? (df[i>>1] & 0xF) : (df[i>>1] >> 4));
      CHECK(got == want[i], "odd-offset token px%d got %X want %X", i, got, want[i]);
    }
    uint8_t d8[7]; uint32_t d32[4];
    CHECK(prle_decode_lut8(enc, sizeof enc, 7, d8, gLut8), "odd token lut8 rejected");
    for (int i = 0; i < 7; i++) CHECK(d8[i] == gLut8[want[i]], "odd token lut8 px%d", i);
    CHECK(prle_decode_lut32(enc, sizeof enc, 7, d32, gLut32), "odd token lut32 rejected");
    std::vector<uint32_t> r32(4); ref_lut32(want, 7, r32.data());
    CHECK(memcmp(d32, r32.data(), 16) == 0, "odd token lut32 mismatch");
  }
  // back-to-back tokens where the second starts at an odd nibble:
  // F 2 0 0 7 | F 4 0 0 7  (nn=10, w=14) -> bytes F2 00 7F 40 07
  {
    uint8_t enc[] = {0xF2, 0x00, 0x7F, 0x40, 0x07};
    uint8_t want[14], df[7], d8[14]; uint32_t d32[7];
    for (int i = 0; i < 14; i++) want[i] = i < 7 ? 2 : 4;
    CHECK(prle_decode_flat(enc, sizeof enc, 14, df), "b2b odd token rejected");
    for (int i = 0; i < 14; i++) {
      uint8_t got = (uint8_t)((i & 1) ? (df[i>>1] & 0xF) : (df[i>>1] >> 4));
      CHECK(got == want[i], "b2b token px%d got %X want %X", i, got, want[i]);
    }
    CHECK(prle_decode_lut8(enc, sizeof enc, 14, d8, gLut8), "b2b lut8 rejected");
    for (int i = 0; i < 14; i++) CHECK(d8[i] == gLut8[want[i]], "b2b lut8 px%d", i);
    CHECK(prle_decode_lut32(enc, sizeof enc, 14, d32, gLut32), "b2b lut32 rejected");
    std::vector<uint32_t> r32(7); ref_lut32(want, 14, r32.data());
    CHECK(memcmp(d32, r32.data(), 28) == 0, "b2b lut32 mismatch");
  }
  // ODD run length landing on an odd px, forcing the decoder's RMW-lead +
  // memset-middle + high-tail all in one token: literal 5, run c=8 N=7, w=8.
  // nibbles: 5 F 8 0 0 7  -> 0x5F 0x80 0x07
  {
    uint8_t enc[] = {0x5F, 0x80, 0x07};
    uint8_t want[8] = {5,8,8,8,8,8,8,8}, df[4];
    CHECK(prle_decode_flat(enc, sizeof enc, 8, df), "odd-lead run rejected");
    for (int i = 0; i < 8; i++) {
      uint8_t got = (uint8_t)((i & 1) ? (df[i>>1] & 0xF) : (df[i>>1] >> 4));
      CHECK(got == want[i], "odd-lead run px%d got %X want %X", i, got, want[i]);
    }
  }
  // pad nibble on odd W, stream ends with a HIGH-nibble literal: w=3, nibbles
  // 1 2 3 (pad 0) -> 0x12 0x30; decoded pad must be 0 even though decode target
  // was pre-filled 0xFF.
  {
    uint8_t enc[] = {0x12, 0x30};
    uint8_t df[2] = {0xFF, 0xFF};
    CHECK(prle_decode_flat(enc, sizeof enc, 3, df), "odd-W pad decode rejected");
    CHECK(df[0] == 0x12 && df[1] == 0x30, "odd-W pad: got %02X %02X want 12 30", df[0], df[1]);
    uint32_t d32[2] = {0xDEADBEEF, 0xDEADBEEF};
    CHECK(prle_decode_lut32(enc, sizeof enc, 3, d32, gLut32), "odd-W lut32 rejected");
    CHECK(d32[0] == gLut32[0x12] && d32[1] == gLut32[0x30], "odd-W lut32 pad word wrong");
  }
}

// ---- (c) malformed-stream decoder attacks --------------------------------------
static void attacks_malformed() {
  uint8_t df[512]; uint8_t d8[1024]; uint32_t d32[512];

  struct Bad { const char *name; std::vector<uint8_t> enc; int w; };
  std::vector<Bad> bads = {
    {"escape+0xF even pos",      {0xFF, 0x00, 0x60}, 8},          // F F 0 0 6
    {"escape+0xF odd pos",       {0x1F, 0xF0, 0x06}, 8},          // 1 F F 0 0 6
    {"N==0 even pos",            {0xF2, 0x00, 0x00}, 8},          // F 2 0 0 0
    {"N==0 odd pos",             {0x3F, 0x20, 0x00}, 8},          // 3 F 2 0 0 0
    {"N overruns w (N=9,w=8)",   {0xF2, 0x00, 0x90}, 8},          // F 2 0 0 9
    {"N overruns after literal", {0x3F, 0x20, 0x08}, 8},          // 3 + run 8 > 8
    {"N=4095 tiny w",            {0xF1, 0xFF, 0xF0}, 16},
    {"empty stream w>0",         {}, 4},
    {"escape at last nibble",    {0x1F}, 8},                      // 1, then F with nothing after
    {"escape 1 nibble short",    {0xF2, 0x00}, 8},                // F 2 0 0 <missing n0>
    {"escape 3 nibbles short",   {0x2F}, 8},                      // 2, F, token truncated
    {"literals exhaust early",   {0x12, 0x34}, 8},                // 4 px, w=8 -> truncated
  };
  for (auto &b : bads) {
    CHECK(!prle_decode_flat (b.enc.data(), b.enc.size(), b.w, df),
          "flat  accepted malformed '%s'", b.name);
    CHECK(!prle_decode_lut8 (b.enc.data(), b.enc.size(), b.w, d8, gLut8),
          "lut8  accepted malformed '%s'", b.name);
    CHECK(!prle_decode_lut32(b.enc.data(), b.enc.size(), b.w, d32, gLut32),
          "lut32 accepted malformed '%s'", b.name);
  }

  // w=0 with any stream (incl empty): decoders should succeed doing nothing.
  {
    uint8_t junk[] = {0xFF, 0xFF};
    CHECK(prle_decode_flat (junk, 2, 0, df),          "flat  rejected w=0");
    CHECK(prle_decode_lut8 (junk, 2, 0, d8, gLut8),   "lut8  rejected w=0");
    CHECK(prle_decode_lut32(junk, 2, 0, d32, gLut32), "lut32 rejected w=0");
    CHECK(prle_decode_flat (junk, 0, 0, df),          "flat  rejected w=0,nb=0");
  }

  // RANDOM GARBAGE STREAM FUZZ: exact-size heap outputs, exact-nb heap inputs.
  // Decoders may return either way; ASan/UBSan police reads past nb and writes
  // past w. If lut8 returns true, EVERY output byte must have been written
  // (sentinel 0xFF is not a lut value) — a true return with unwritten pixels
  // would mean px bookkeeping is broken.
  std::uniform_int_distribution<int> dw(1, 640), dnb(0, 400);
  for (int it = 0; it < 30000; it++) {
    int w = dw(rng);
    size_t nb = (size_t)dnb(rng);
    uint8_t *enc = (uint8_t *)malloc(nb ? nb : 1);
    for (size_t i = 0; i < nb; i++) enc[i] = (uint8_t)rng();
    if (it % 3 == 0) for (size_t i = 0; i < nb; i++) enc[i] |= 0xF0;    // escape-dense
    if (it % 5 == 0) for (size_t i = 0; i < nb; i++) enc[i] = 0xFF;     // all-escape
    size_t st = (size_t)PRLE_STRIDE(w);
    uint8_t *f  = (uint8_t *)malloc(st);
    uint8_t *o8 = (uint8_t *)malloc((size_t)w); memset(o8, 0xFF, (size_t)w);
    uint32_t *o32 = (uint32_t *)malloc(((size_t)w + 1) / 2 * 4);
    (void)prle_decode_flat(enc, nb, w, f);
    bool ok8 = prle_decode_lut8(enc, nb, w, o8, gLut8);
    (void)prle_decode_lut32(enc, nb, w, o32, gLut32);
    if (ok8)
      for (int i = 0; i < w; i++)
        CHECK(o8[i] != 0xFF, "lut8 returned true with unwritten px%d (w=%d)", i, w);
    free(enc); free(f); free(o8); free(o32);
  }
}

// ---- run-list encoder: bound + equivalence ------------------------------------
static void attacks_runs_encoder() {
  std::vector<uint8_t> px(700);
  std::vector<uint16_t> runs;
  std::uniform_int_distribution<int> dw(1, 640), dc(0, 14);
  for (int it = 0; it < 6000; it++) {
    int w = dw(rng);
    runs.clear();
    int x = 0;
    while (x < w) {
      int c = dc(rng);
      runs.push_back((uint16_t)((x << 4) | c));
      // deliberately include lengths 1..8 with emphasis on 5/6/7, and allow
      // ADJACENT SAME-COLOR runs (encoder must still be correct + bounded)
      int len;
      switch (it % 4) {
        case 0: len = 5; break;
        case 1: len = 6; break;
        case 2: len = 7; break;
        default: len = 1 + (int)(rng() % 60); break;
      }
      for (int t = 0; t < len && x < w; t++) px[(size_t)x++] = (uint8_t)c;
    }
    size_t st = (size_t)PRLE_STRIDE(w);
    uint8_t *enc = (uint8_t *)malloc(st);              // EXACT slot
    size_t el = prle_encode_runs(runs.data(), (int)runs.size(), w, enc);
    CHECK(el <= st, "runs w=%d nRuns=%zu: %zu > stride %zu (BOUND BROKEN)",
          w, runs.size(), el, st);
    uint8_t *df = (uint8_t *)malloc(st);
    bool ok = prle_decode_flat(enc, el, w, df);
    CHECK(ok, "runs w=%d: decode rejected runs-encoder output", w);
    if (ok)
      for (int i = 0; i < w; i++) {
        uint8_t got = (uint8_t)((i & 1) ? (df[i>>1] & 0xF) : (df[i>>1] >> 4));
        CHECK(got == px[(size_t)i], "runs w=%d px%d: got %X want %X", w, i, got, px[(size_t)i]);
        if (got != px[(size_t)i]) break;
      }
    free(enc); free(df);
  }
  // fixed cases: whole-line single run; run of exactly 5 as the ONLY run (w=5);
  // 5/6/7 at start and end
  struct { int w; std::vector<uint16_t> rl; } fx[] = {
    {640, {(0<<4)|8}},
    {5,   {(0<<4)|8}},
    {6,   {(0<<4)|8}},
    {7,   {(0<<4)|8}},
    {12,  {(0<<4)|8, (5<<4)|3}},                      // 5 then 7
    {12,  {(0<<4)|8, (6<<4)|3}},                      // 6 then 6
    {12,  {(0<<4)|8, (7<<4)|3}},                      // 7 then 5
    {11,  {(0<<4)|8, (5<<4)|8}},                      // adjacent SAME color 5+6
  };
  for (auto &f : fx) {
    std::vector<uint8_t> want((size_t)f.w);
    for (size_t k = 0; k < f.rl.size(); k++) {
      int xs = f.rl[k] >> 4, xe = (k + 1 < f.rl.size()) ? (f.rl[k+1] >> 4) : f.w;
      for (int i = xs; i < xe; i++) want[(size_t)i] = (uint8_t)(f.rl[k] & 0xF);
    }
    size_t st = (size_t)PRLE_STRIDE(f.w);
    std::vector<uint8_t> enc(st), df(st);
    size_t el = prle_encode_runs(f.rl.data(), (int)f.rl.size(), f.w, enc.data());
    CHECK(el <= st, "runs-fixed w=%d bound", f.w);
    CHECK(prle_decode_flat(enc.data(), el, f.w, df.data()), "runs-fixed w=%d decode", f.w);
    for (int i = 0; i < f.w; i++) {
      uint8_t got = (uint8_t)((i & 1) ? (df[(size_t)(i>>1)] & 0xF) : (df[(size_t)(i>>1)] >> 4));
      CHECK(got == want[(size_t)i], "runs-fixed w=%d px%d", f.w, i);
    }
  }
}

int main() {
  init_luts();
  attacks_bound();
  attacks_garbage_0xF();
  attacks_alignment();
  attacks_malformed();
  attacks_runs_encoder();
  printf("%ld checks, %d failures\n", g_checks, g_fail);
  printf(g_fail ? "*** ISSUES FOUND ***\n" : "ALL ATTACKS REPELLED\n");
  return g_fail ? 1 : 0;
}
