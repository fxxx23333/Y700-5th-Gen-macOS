// SPDX-License-Identifier: BSD-2-Clause-Patent
// DPU 13 external route. Derive both the register image and the post-flush
// comparisons from the same validated source rectangles.
#pragma once
#include <BaldurDpWindow.h>
#include "DpExternalModes.h"

namespace sm8750dp::baldur {

struct ScanoutConfig {
  uint32_t fbIova = uint32_t(kDefaultSplashFb);
  uint32_t fbWidth = 1904u;
  uint32_t fbHeight = 3040u;
  uint32_t fbStride = 7616u;
};

struct DmaRect {
  uint32_t width = 0, height = 0, srcX = 0, outX = 0, outY = 0;
  uint32_t size() const { return (height << 16) | width; }
  uint32_t output() const { return (outY << 16) | outX; }
};

struct ScanoutPlan {
  ScanoutConfig fb{};
  DmaRect pipes[2]{};
  DpPixelFormat format = DpPixelFormat::Rgb8;
  uint32_t srcFormat = 0, unpack = 0;
  uint64_t bytes = 0;
  bool dual = false, experimental = false, registered = false;

  uint32_t dmaMask() const { return dual ? 3u : 1u; }
  uint32_t layerMask() const { return dmaMask() << 2; }
  uint32_t flushMask() const { return (dmaMask() << 11) | (dmaMask() << 8) | (dual ? 1u << 23 : 0u); }
  uint32_t xinMask() const { return (1u << kDma0XinId) | (dual ? 1u << kDma1XinId : 0u); }

  bool sameLayout(const ScanoutPlan &other) const
  {
    return dual == other.dual && srcFormat == other.srcFormat && unpack == other.unpack &&
           experimental == other.experimental && fb.fbWidth == other.fb.fbWidth &&
           fb.fbHeight == other.fb.fbHeight && fb.fbStride == other.fb.fbStride;
  }

  bool disjoint(const ScanoutPlan &other) const
  {
    return fb.fbIova + bytes <= other.fb.fbIova || other.fb.fbIova + other.bytes <= fb.fbIova;
  }

  bool layout(uint32_t width, uint32_t height)
  {
    if (!fb.fbWidth || !fb.fbHeight || fb.fbHeight > 0xffffu || fb.fbWidth > 0xffffu ||
        !bytes || fb.fbStride < fb.fbWidth * 4u || fb.fbStride > 0xffffu || (fb.fbStride & 63u) ||
        uint64_t(fb.fbStride) * fb.fbHeight > bytes || (dual && (width & 1u))) return false;
    const uint32_t w = fb.fbWidth < width ? fb.fbWidth : width;
    const uint32_t h = fb.fbHeight < height ? fb.fbHeight : height;
    const uint32_t x = (width - w) / 2u, y = (height - h) / 2u;
    const uint32_t left = dual ? width / 2u - x : w;
    pipes[0] = {left, h, 0, x, y};
    // LM3 subtracts LM2.width from OUT_XY. Its coordinate is in the full CRTC.
    if (dual) pipes[1] = {w - left, h, left, width / 2u, y};
    for (unsigned n = 0; n < (dual ? 2u : 1u); ++n) {
      const auto &p = pipes[n];
      if (!baldurdp::validSourceRect(bytes, fb.fbStride, p.srcX, 0, p.width, p.height)) return false;
    }
    return true;
  }

  template <class Hal>
  bool latchedAt(Hal &hal, uint32_t expectedIova, uint32_t expectedStride, uint32_t *whyOut = nullptr) const
  {
    uint32_t fail = 0;
    for (unsigned n = 0; n < (dual ? 2u : 1u); ++n) {
      const uint32_t base = n ? kDma1Rec0 : kDma0Rec0;
      const auto &p = pipes[n];
      if (hal.rdMdss(base + kRecCurrentSrc0Addr) != expectedIova) fail |= 1u << 0;
      if (hal.rdMdss(base + kRecSrcFormat) != srcFormat) fail |= 1u << 1;
      if (hal.rdMdss(base + kRecUnpackPattern) != unpack) fail |= 1u << 2;
      if (hal.rdMdss(base + kRecYStride0) != expectedStride) fail |= 1u << 3;
      if (hal.rdMdss(base + kRecImgSize) != ((fb.fbHeight << 16) | fb.fbWidth)) fail |= 1u << 4;
      if (hal.rdMdss(base + kRecSrcSize) != p.size()) fail |= 1u << 5;
      if (hal.rdMdss(base + kRecOutSize) != p.size()) fail |= 1u << 6;
      if (hal.rdMdss(base + kRecSrcXy) != p.srcX) fail |= 1u << 7;
      if (hal.rdMdss(base + kRecOutXy) != p.output()) fail |= 1u << 8;
      if (hal.rdMdss(base + kRecOpMode)) fail |= 1u << 9;
      if (hal.rdMdss(base + kRecDecimation)) fail |= 1u << 10;
      if (hal.rdMdss(base + kRecCdpCntl) != kRecCdpPreload64Enable) fail |= 1u << 11;
    }
    if (hal.rdMdss(kIntf0 + kIntfPanelFormat) != dpPixelFormatInfo(format).panelFormat) fail |= 1u << 12;
    if (whyOut) *whyOut = fail;
    return fail == 0u;
  }

  template <class Hal>
  bool latched(Hal &hal, uint32_t *whyOut = nullptr) const
  {
    return latchedAt(hal, fb.fbIova, fb.fbStride, whyOut);
  }

  // Retarget active DMA pipe(s) to `iova` / `stride` and trigger a CTL1 DMA-only flush.
  // Both pipes share base `iova` when dual-LM is active because DMA1 REC0 uses SRC_XY = left.
  template <class Hal>
  uint32_t directShow(Hal &hal, uint32_t iova, uint32_t stride) const
  {
    for (unsigned n = 0; n < (dual ? 2u : 1u); ++n) {
      const uint32_t base = n ? kDma1Rec0 : kDma0Rec0;
      if (stride && hal.rdMdss(base + kRecYStride0) != stride) hal.wrMdss(base + kRecYStride0, stride);
      hal.wrMdss(base + kRecSrc0Addr, iova);
    }
    const uint32_t bits = (1u << 17) | (dmaMask() << 11);
    hal.wrMdss(kCtl1 + kCtlFlush, bits);
    return bits;
  }

  template <class Hal>
  bool directFlushClear(Hal &hal) const
  {
    const uint32_t bits = (1u << 17) | (dmaMask() << 11);
    return (hal.rdMdss(kCtl1 + kCtlFlush) & bits) == 0u;
  }

  template <class Hal>
  uint32_t currentSrc0Addr(Hal &hal, unsigned pipe = 0) const
  {
    const uint32_t base = (pipe && dual) ? kDma1Rec0 : kDma0Rec0;
    return hal.rdMdss(base + kRecCurrentSrc0Addr);
  }

  template <class Hal>
  void pipeErrors(Hal &hal, uint32_t &err0, uint32_t &err1) const
  {
    err0 = hal.rdMdss(kDma0Rec0 + 0xccu);
    err1 = hal.rdMdss(kDma0Rec0 + kRecUbwcErrorStatus);
  }
};

// CTL1 is dedicated to INTF0 only while the saved route matches. Other CTLs
// may run the panel concurrently, including its DSI and DSC resources.
template <class Hal>
bool routeAvailable(Hal &hal, const ScanoutPlan *owned, const ScanoutPlan &next, uint32_t *whyOut = nullptr)
{
  const auto fail = [&](uint32_t bit) {
    if (whyOut) *whyOut = bit;
    return false;
  };
  if (whyOut) *whyOut = 0;
  if (!hal.displayAccessible()) return fail(1u << 0);
  const uint32_t dma = next.dmaMask() | (owned ? owned->dmaMask() : 0u);
  const uint32_t layers = dma << 2;
  const uint32_t flush = (dma << 11) | (dma << 8);
  for (unsigned n = 0; n < 6; ++n) {
    const uint32_t ctl = kCtl0 + n * kCtlStride;
    const uint32_t intfs = hal.rdMdss(ctl + kCtlIntfActive);
    const uint32_t master = hal.rdMdss(ctl + kCtlIntfMaster);
    const uint32_t pipes = hal.rdMdss(ctl + kCtlPipeActive);
    const uint32_t fetch = hal.rdMdss(ctl + kCtlFetchActive);
    const uint32_t lm = hal.rdMdss(ctl + kCtlLayerActive);
    const uint32_t merge = hal.rdMdss(ctl + kCtlMerge3dActive);
    const uint32_t pending = hal.rdMdss(ctl + kCtlFlush);
    if (ctl != kCtl1) {
      if (((intfs | master) & 1u) || ((pipes | fetch) & dma) || (lm & layers) ||
          (merge & 2u) || (pending & flush) ||
          ((pending & (1u << 23)) && (hal.rdMdss(ctl + kCtlMerge3dFlush) & 2u)) ||
          ((pending & (1u << 31)) && (hal.rdMdss(ctl + kCtlIntfFlush) & 1u))) return fail(1u << 1);
      continue;
    }
    const uint32_t ourDma = owned ? owned->dmaMask() : 0u;
    if (pending) return fail(1u << 2);
    if (intfs != unsigned(owned != nullptr) || master != intfs) return fail(1u << 3);
    if (pipes != ourDma || fetch != ourDma) return fail(1u << 4);
    if (lm != (ourDma << 2) || merge != (owned && owned->dual ? 2u : 0u)) return fail(1u << 5);
    if (hal.rdMdss(ctl + kCtlWbActive) || hal.rdMdss(ctl + kCtlCwbActive) ||
        hal.rdMdss(ctl + kCtlDscActive) || hal.rdMdss(ctl + kCtlCdmActive)) return fail(1u << 6);
  }
  // Both sides of an INTF mux can claim a PP. Never modify a PP still
  // referenced by a different interface, even when its CTL is quiescent.
  for (unsigned n = 1; n < 4; ++n) {
    const uint32_t mux = hal.rdMdss(kIntf0 + n * (kIntf1 - kIntf0) + kIntfMux);
    if (((1u << (mux & 15u)) | (1u << ((mux >> 16) & 15u))) & layers) return fail(1u << 7);
  }
  const uint32_t mux = hal.rdMdss(kIntf0 + kIntfMux) & kIntfMuxMask;
  if (mux != (owned ? kIntfMuxPp2 : kIntfMuxNone) ||
      (hal.rdMdss(kIntf0 + kIntfTimingEn) & 1u) != unsigned(owned != nullptr)) return fail(1u << 8);
  if (hal.rdMdss(kMerge3d1 + kMerge3dMux) ||
      hal.rdMdss(kMerge3d1 + kMerge3dMode) != (owned && owned->dual ? kMerge3dModeHRowInt : 0u)) return fail(1u << 9);
  // On SM8850 (DPU 13.0 / kaanapali), MDP_DP_PHY_INTF_SEL (+0x460) is unused / RAZ-WI
  // (dp_sel=0x0; INTF0 is fixed to DP0). Reject only a non-zero conflicting route.
  const uint32_t route = hal.rdMdss(kMdpTopDpPhyIntfSel) & kDp0RouteMask;
  if (route && route != kMdpDpPhyIntfSelDp0) return fail(1u << 10);
  const uint32_t xins = next.xinMask() | (owned ? owned->xinMask() : 0u);
  // Only check CTRL0 (software halt request). CTRL1[31:16] (sde_hw_get_xin_halt_status)
  // reports 1 whenever a XIN has no in-flight AXI transactions (idle at boot / VBLANK /
  // post-disable), so treating CTRL1[31:16] != 0 as busy falsely triggers route-busy (bit 11).
  if (hal.rdVbif(kVbifXinHaltRequest) & xins) return fail(1u << 11);
  return true;
}

// Per-XIN halt is an experimental stop handshake, not proof that a dynamic
// allocation can be freed. Matches Qualcomm sde_vbif.c (sde_vbif_halt_xin_mask):
// CTRL1[31:16] is true when the XIN is already idle (no AXI transactions in flight),
// so skip halting already-idle XINs, halt any busy XIN until CTRL1[31:16] sets (up to
// 0x4000 us), and release only CTRL0 bits acquired by this call (CTRL1[31:16] stays 1
// once idle and must not be polled to 0).
template <class Hal, class Accessible>
bool haltAndRelease(Hal &hal, bool dual, Accessible accessible)
{
  constexpr uint32_t bits[] = {1u << kDma0XinId, 1u << kDma1XinId};
  const auto idleBits = [&]() { return hal.rdVbif(kVbifXinHaltAck) >> kVbifXinHaltAckShift; };
  const auto waitHalted = [&](uint32_t bit) {
    for (unsigned i = 0; i < 0x4000u; ++i) {
      if (!accessible()) return false;
      if ((hal.rdVbif(kVbifXinHaltRequest) & bit) && (idleBits() & bit)) return true;
      hal.delayUs(1);
    }
    return false;
  };
  uint32_t ownedMask = 0;
  bool ok = true;
  const unsigned count = dual ? 2u : 1u;
  for (unsigned n = 0; n < count; ++n) {
    const uint32_t bit = bits[n];
    if (!accessible()) { ok = false; break; }
    const uint32_t request = hal.rdVbif(kVbifXinHaltRequest);
    if (request & bit) { ok = false; break; }
    if (idleBits() & bit) continue;
    hal.wrVbif(kVbifXinHaltRequest, request | bit);
    ownedMask |= bit;
    if (!waitHalted(bit)) { ok = false; break; }
  }
  for (unsigned n = count; n > 0; --n) {
    const uint32_t bit = bits[n - 1u];
    if (!(ownedMask & bit)) continue;
    if (!accessible()) return false;
    const uint32_t request = hal.rdVbif(kVbifXinHaltRequest);
    if (!(request & bit)) {
      ok = false;
    } else {
      hal.wrVbif(kVbifXinHaltRequest, request & ~bit);
      if (hal.rdVbif(kVbifXinHaltRequest) & bit) ok = false;
    }
  }
  return ok;
}

}  // namespace sm8750dp::baldur
