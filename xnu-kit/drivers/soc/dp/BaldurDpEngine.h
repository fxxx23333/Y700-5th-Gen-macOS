// SPDX-License-Identifier: BSD-2-Clause-Patent
// Portable SM8850 (kaanapali / baldur) DisplayPort Alt Mode hardware engine.
// Implements a 4-level safe bring-up ladder gated behind strict live clock/GDSC checks:
//   Level 1: Read-only hardware survey (GCC, TCSR, DISPCC, QMP v8, MDSS/DPU13, clock-gated DP0, FSA4480).
//   Level 2: FSA4480 SBU mux (USB2 preserved) + QMP v8 DP AUX init + DISPCC AUX + DP AUX DPCD/EDID probe.
//   Level 3: Full QMP v8 DP PLL (qmp_v6_n4_dp_serdes_tbl, PLL_IVCO=0x07) + DISPCC LINK/PIXEL0 + DpHotplug
//            TPS1..4 link training + DP Mainlink MSA/TU + optional DP P0 checkerboard TPG.
//   Level 4: DPU 13.0 INTF0 + CTL1 + LM2 + DMA0 REC0 external framebuffer scanout (strictly isolated from
//            built-in panel CTL0 / INTF1 / INTF2 / LM0 / LM1 / VIG0 / VIG1).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "BaldurDpDirect.h"
#include "BaldurDpDisplayInfo.h"
#include "BaldurDpMapping.h"
#include "BaldurDpScanout.h"
#include "BaldurDpSession.h"
#include "BaldurDpSmmu.h"
#include "BaldurDpSound.h"
#include "DpEdid.h"
#include "DpExternalModes.h"
#include "DpHotplug.h"
#include "DpHw.h"
#include "DpLinkTrain.h"
#include "DpPort.h"
#include "DpQmpPhy.h"
#include "Fsa4480.h"

namespace sm8750dp::baldur {

enum class EngineLevel : uint32_t {
  Disabled = 0,
  Survey = 1,
  AuxEdid = 2,
  LinkStream = 3,
  DpuScanout = 4,
};

enum class EngineStatus : uint8_t {
  Idle = 0,
  SurveyOnly,
  Unclocked,
  UnsupportedPin,
  Fsa4480Error,
  ClockError,
  QmpError,
  AuxError,
  EdidError,
  TrainFailed,
  StreamFailed,
  DpuConflict,
  AuxEdidReady,
  StreamingTpg,
  StreamingDpu,
  Pending,
};

inline const char *engineStatusName(EngineStatus s)
{
  switch (s) {
    case EngineStatus::Idle: return "idle";
    case EngineStatus::SurveyOnly: return "survey-only";
    case EngineStatus::Unclocked: return "unclocked";
    case EngineStatus::UnsupportedPin: return "unsupported-pin";
    case EngineStatus::Fsa4480Error: return "fsa4480-error";
    case EngineStatus::ClockError: return "clock-error";
    case EngineStatus::QmpError: return "qmp-error";
    case EngineStatus::AuxError: return "aux-error";
    case EngineStatus::EdidError: return "edid-error";
    case EngineStatus::TrainFailed: return "train-failed";
    case EngineStatus::StreamFailed: return "stream-failed";
    case EngineStatus::DpuConflict: return "dpu-panel-conflict";
    case EngineStatus::AuxEdidReady: return "aux-edid-ready";
    case EngineStatus::StreamingTpg: return "streaming-tpg";
    case EngineStatus::Pending: return "pending";
    case EngineStatus::StreamingDpu: return "streaming-dpu";
  }
  return "?";
}

struct ClockGates {
  uint32_t gccDispAhb = 0, gccUsb30Gdsc = 0, gccUsb3PhyGdsc = 0;
  uint32_t gccUsb3PhyAux = 0, gccUsb3PhyComAux = 0, gccUsb3PhyPipe = 0;
  uint32_t tcsrUsb3Clkref = 0;
  uint32_t dispMdssGdsc = 0, dispInt2Gdsc = 0, dispAhb = 0, dispMdp = 0;
  uint32_t dispDpAux = 0, dispDpLink = 0, dispDpLinkIntf = 0, dispDpPixel0 = 0;

  bool mdssGdscOn() const { return (dispMdssGdsc & kGdscPwrOn) != 0; }
  bool int2GdscOn() const { return (dispInt2Gdsc & kGdscPwrOn) != 0; }
  bool mdssAhbOn() const { return (dispAhb & kCbcrClkOff) == 0; }
  bool mdssMdpOn() const { return (dispMdp & kCbcrClkOff) == 0; }
  bool dpAuxOn() const { return (dispDpAux & kCbcrClkOff) == 0; }
  bool dpLinkOn() const { return (dispDpLink & kCbcrClkOff) == 0; }
  bool dpLinkIntfOn() const { return (dispDpLinkIntf & kCbcrClkOff) == 0; }
  bool dpPixel0On() const { return (dispDpPixel0 & kCbcrClkOff) == 0; }
  bool usb3PhyGdscOn() const { return (gccUsb3PhyGdsc & kGdscPwrOn) != 0; }
  bool usb3PhyAuxOn() const { return (gccUsb3PhyAux & kCbcrClkOff) == 0; }
  bool usb3PhyComAuxOn() const { return (gccUsb3PhyComAux & kCbcrClkOff) == 0; }
  bool usb3ClkrefOn() const { return (tcsrUsb3Clkref & 1u) != 0; }

  bool canAccessQmp() const { return usb3PhyGdscOn() && usb3PhyAuxOn() && usb3PhyComAuxOn(); }
  bool canAccessMdss() const { return mdssGdscOn() && mdssAhbOn(); }
  bool canAccessDpCore() const { return mdssGdscOn() && mdssAhbOn() && dpAuxOn(); }
  bool canAccessDpLink() const { return canAccessDpCore() && dpLinkOn() && dpLinkIntfOn(); }
  bool canAccessDpP0() const { return canAccessDpLink() && dpPixel0On(); }
};

struct DisplaySmmuSnapshot {
  bool valid = false;
  bool unique = false;
  bool cbRead = false;
  uint32_t smrIdx = 0, smr = 0, s2cr = 0;
  uint32_t bank = 0, cbOff = 0, cbar = 0, cba2r = 0;
  uint32_t sctlr = 0, tcr = 0, fsr = 0;
  uint64_t ttbr0 = 0, far = 0;
};

// Decode live SM8850 DISP_CC_MDSS_MDP_CLK frequency (kHz) from DISP_CC_PLL0 + MDP RCG CFG.
inline uint32_t decodeMdpClkKhz(uint32_t pllLVal, uint32_t pllAlphaVal, uint32_t pllUserCtl, uint32_t mdpRcgCfg)
{
  const uint32_t src = (mdpRcgCfg >> 8) & 7u;
  const uint32_t hid = mdpRcgCfg & 0x1fu;
  const uint32_t div2 = hid ? (hid + 1u) : 2u; // half-integer divider * 2 (hid=5 -> /3.0 -> div2=6)
  if (src == 0u) return uint32_t((19200ULL * 2ULL) / div2);
  if (src != 1u) return 0u;
  const uint32_t l = pllLVal & 0xffffu;
  const uint32_t alpha = pllAlphaVal & 0xffffu;
  if (!l) return 0u;
  const uint32_t postDiv = ((pllUserCtl >> 8) & 0xfu) + 1u;
  const uint64_t vcoKhz = (((uint64_t(l) << 16) | uint64_t(alpha)) * 19200ULL) >> 16;
  return uint32_t((vcoKhz * 2ULL) / (uint64_t(postDiv) * div2));
}

struct SurveySnapshot {
  ClockGates gates{};
  bool qmpRead = false;
  uint32_t qmpPhyMode = 0, qmpTypecCtrl = 0, qmpResetOvrd = 0;
  uint32_t qmpDpPhyPdCtl = 0, qmpDpPhyMode = 0, qmpDpPhyStatus = 0;
  uint32_t qmpSerdesCmn = 0, qmpSerdesCReady = 0;

  bool mdssRead = false;
  uint32_t mdssHwRev = 0, mdpDpPhyIntfSel = 0, mdpRcgCfg = 0;
  uint32_t pll0Mode = 0, pll0Opmode = 0, pll0LVal = 0, pll0AlphaVal = 0, pll0UserCtl = 0, mdpClkKhz = 0;
  uint32_t ctl0IntfActive = 0, ctl0PipeActive = 0;
  uint32_t ctl1IntfActive = 0, ctl1PipeActive = 0;
  uint32_t intf0TimingEn = 0, intf1FrameCount = 0, intf1Cfg2 = 0, intf1Mux = 0, pp0PpbFifo = 0;
  uint32_t vig0Addr = 0, vig0Stride = 0, vig0Format = 0, vig0Unpack = 0;
  uint32_t vig0OpMode = 0, vig1OutXy = 0, lm1OpMode = 0;
  uint32_t vig0DangerLut = 0, vig0SafeLut = 0, vig0Creq0 = 0, vig0Creq1 = 0, vig0QosCtrl = 0;
  uint32_t vbifRdLim0 = 0, vbifRdLim1 = 0, vbifMem0 = 0, vbifQosRp0 = 0;
  DisplaySmmuSnapshot smmu{};

  bool dpCoreRead = false;
  uint32_t dpHwVersion = 0, dpIntrStatus = 0, dpHpdIntStatus = 0, dpAuxStatus = 0;

  bool dpLinkRead = false;
  uint32_t dpMainlinkCtrl = 0, dpMainlinkReady = 0;

  Fsa4480Snapshot fsa{};
};

// Persistent snapshot captured right after active stream bring-up (survives subsequent HDMI unplug).
struct ActiveStreamSnapshot {
  bool valid = false;
  bool dualLm = false;
  bool wideBus = false;
  bool tpg = false;
  bool mainlinkReady = false;
  bool intf0Underrun = false;
  bool intf0Vsync = false;
  uint32_t linkRateKhz = 0;
  uint32_t lanes = 0;
  uint32_t modeW = 0, modeH = 0, modePixelHz = 0;
  uint32_t fbIova = 0, fbW = 0, fbH = 0, fbStride = 0;
  uint32_t tuReg = 0, vbReg = 0, vb2Reg = 0;
  uint32_t pxl0Cfg = 0, pxl0M = 0, pxl0N = 0, linkDiv = 0;
  uint32_t dpPhySel = 0, intf0Status = 0, intf0FrameCount = 0, intf0FrameDelta = 0, intf0LineCount = 0;
  uint32_t intf0Cfg2 = 0, intf0AlignCtrl = 0, intf0Mux = 0, intf0UrLine = 0, pp2PpbFifo = 0, pp3PpbFifo = 0;
  uint32_t ctl1Flush = 0, ctl1Master = 0, dma0CurAddr = 0, dma1CurAddr = 0, vig0OpMode = 0;
  uint32_t dpMainlinkCtrl = 0, dpP0TimingEn = 0;
  uint32_t vbifRdLim0 = 0, vbifRdLim1 = 0, vbifMem0 = 0, vbifQosRp0 = 0;
  DisplaySmmuSnapshot smmu{};
  uint8_t bpc = 0;
  uint32_t srcFormat = 0;
  bool smmuRecovered = false;
};

// Compact link training trace captured during EngineSink callbacks so any train-failed exposes
// exact DPCD 0x00600 power wake state and 0x202..0x207 lane status bytes in BaldurDpDetail / IOLog.
struct TrainDiagSnapshot {
  bool valid = false;
  bool d0Attempted = false;
  bool d0Ok = false;
  uint8_t d0Before = 0xff;
  uint8_t d0After = 0xff;
  uint8_t retries = 0;
  uint8_t eqFallback = 0; // 0=none, 3=downgraded from TPS4, 2=forced TPS2
  uint8_t attempts = 0;
  uint8_t auxErrors = 0;
  uint8_t lastAuxStatus = 0;
  uint8_t lastPattern = 0;
  bool sawTps1 = false;
  bool sawEq = false;
  bool crEverPassed = false;
  uint32_t firstRateKhz = 0;
  uint32_t lastRateKhz = 0;
  uint8_t firstLanes = 0;
  uint8_t lastLanes = 0;
  uint8_t lastSwing = 0;
  uint8_t lastPre = 0;
  uint8_t firstStatus[6] = {};
  uint8_t lastStatus[6] = {};
  bool hasFirstStatus = false;
  bool hasLastStatus = false;
  bool tps1Ready = false;

  void resetForRetry(uint8_t nextEqFallback)
  {
    if (retries < 255u) ++retries;
    eqFallback = nextEqFallback;
    attempts = 0;
    auxErrors = 0;
    lastAuxStatus = 0;
    lastPattern = 0;
    sawTps1 = false;
    sawEq = false;
    crEverPassed = false;
    tps1Ready = false;
    firstRateKhz = 0;
    lastRateKhz = 0;
    firstLanes = 0;
    lastLanes = 0;
    lastSwing = 0;
    lastPre = 0;
    memset(firstStatus, 0, sizeof(firstStatus));
    memset(lastStatus, 0, sizeof(lastStatus));
    hasFirstStatus = false;
    hasLastStatus = false;
  }
};

// Compact QMP v8 / DISPCC / DP0 register dump captured at cold boot (survey), pre-plug
// (right before prepareAuxHardware), and post-PHY / post-TPS1 on the first attempt of each plug.
// Preserved across teardownHardware() so IOReg "BaldurDpPhyDump" & IOLog always expose exact
// live hardware registers from the last plug attempt.
struct PhyDumpSnapshot {
  bool bootValid = false;
  uint32_t bootComMode = 0, bootComSwReset = 0, bootComPd = 0, bootComTypec = 0, bootComOvrd = 0;
  uint32_t bootPhyCfg = 0, bootPhyPd = 0, bootPhyMode = 0, bootPhySt = 0;
  uint32_t bootSdCmn = 0, bootSdCReady = 0;

  bool preValid = false;
  uint32_t preComMode = 0, preComPd = 0, preComOvrd = 0, prePhyPd = 0, preTxABias = 0, preTxBBias = 0;

  bool valid = false;
  uint32_t plugCount = 0;
  uint8_t orientation = 0, pin = 0, lanes = 0;
  uint32_t rateKhz = 0;
  bool tps1Ready = false;
  bool linkRcgParkOk = true;
  bool pixel0RcgParkOk = true;

  uint32_t comMode = 0, comSwReset = 0, comPd = 0, comSwi = 0, comTypec = 0, comOvrd = 0;
  uint32_t phyCfg = 0, phyCfg1 = 0, phyPd = 0, phyMode = 0, phyVcoDiv = 0, phySt = 0, phySpare0 = 0;
  uint32_t sdCmn = 0, sdCReady = 0, sdResetSm = 0, sdBiasEn = 0;
  uint32_t txADrv = 0, txAEmp = 0, txABias = 0, txAHz = 0, txAPol = 0;
  uint32_t txBDrv = 0, txBEmp = 0, txBBias = 0, txBHz = 0, txBPol = 0;
  uint32_t ccLinkRcgCmd = 0, ccLinkRcgCfg = 0, ccLinkDiv = 0, ccLinkCbcr = 0, ccLinkIntfCbcr = 0;
  uint32_t ccPxlRcgCmd = 0, ccPxlRcgCfg = 0, tcsrUsb3Ref = 0;
  uint32_t dpMlCtrl = 0, dpStateCtrl = 0, dpCfgCtrl = 0, dpLaneMap = 0, dpMlReady = 0;
  uint32_t dpAhbPhyCtrl = 0, dpAhbClkCtrl = 0, dpAhbClkActive = 0;
};

template <typename Hal>
class BaldurDpEngine {
 public:
  BaldurDpEngine() = default;
  explicit BaldurDpEngine(Hal &hal) : hal_(&hal) {}
  void attach(Hal &hal) { hal_ = &hal; }

  void setLevel(EngineLevel level) { level_ = level; }
  void setTpg(bool enable) { tpg_ = enable; }
  void setMaxWidth(uint32_t maxW) { maxWidth_ = maxW; }
  void setScanoutConfig(const ScanoutConfig &cfg) { scanout_ = cfg; }
  void setDirectTablePa(uint64_t pa) { directTablePa_ = pa; }
  void setDirectEnabled(bool enabled) { directEnabled_ = enabled; }
  void markDirectSmmuNeedsVerify() { directNeedReverify_ = true; }
  const char *lastPrepareError() const { return lastPrepareError_; }
  void setAudioMode(DpAudioMode mode) { sound_.mode = mode; }
  void setAudioSink(const DpSoundSink &sink) { sound_.sink = sink; }
  EngineLevel level() const { return level_; }
  bool tpgEnabled() const { return tpg_; }
  uint32_t maxWidth() const { return maxWidth_; }
  EngineStatus status() const { return status_; }
  bool isStreaming() const { return status_ == EngineStatus::StreamingDpu || status_ == EngineStatus::StreamingTpg; }
  uint32_t generation() const { return generation_; }
  uint32_t activeModeIndex() const { return activeModeIndex_; }
  const ScanoutConfig &scanoutConfig() const { return scanout_; }
  const BaldurDpSmmu &directSmmu() const { return directSmmu_; }
  uint32_t directFaults() const { return directFaults_; }
  const DpSoundController &sound() const { return sound_; }
  const SurveySnapshot &lastSurvey() const { return survey_; }
  const Fsa4480Snapshot &lastFsa() const { return fsa_; }
  const PortState &portState() const { return port_; }
  const DpHotplug &hotplug() const { return hotplug_; }
  const EdidInfo &edidInfo() const { return edid_; }
  const DpExternalModes &modes() const { return modes_; }
  const DpReceiverCaps &receiverCaps() const { return caps_; }
  DpLink activeLink() const { return activeLink_; }
  const DpExternalTiming &activeMode() const { return activeMode_; }
  const ActiveStreamSnapshot &lastActiveStream() const { return lastActive_; }
  const TrainDiagSnapshot &trainDiag() const { return trainDiag_; }
  const PhyDumpSnapshot &phyDump() const { return phyDump_; }
  uint32_t dpHwVersion() const { return dpHwVersion_; }
  uint32_t edidLength() const { return edidBytes_; }
  const uint8_t *edidRaw() const { return edidRaw_; }
  bool dpuActive() const { return dpuActive_; }
  bool dualLmActive() const { return dualLmActive_; }
  bool wideBusActive() const { return wideBusActive_; }
  bool tpgActive() const { return tpgActive_; }
  bool linkPowered() const { return linkPowered_; }
  DpHotplugStatus lastHotplugStatus() const { return lastHotplugStatus_; }
  EdidStatus lastEdidStatus() const { return lastEdidStatus_; }
  uint8_t lastPhyStage() const { return lastPhyStage_; }
  uint8_t lastStreamStage() const { return lastStreamStage_; }
  uint32_t lastStm6Flags() const { return lastStm6Flags_; }
  uint32_t lastScanoutFailMask() const { return lastScanoutFailMask_; }
  uint32_t lastRouteFailMask() const { return lastRouteFailMask_; }
  uint32_t lastLatchFailMask() const { return lastLatchFailMask_; }

  void setManaged(bool enable) { managed_ = enable; }
  void setRgb10(bool enable) { rgb10_ = enable; }
  bool rgb10Enabled() const { return rgb10_ && managed_ && !useTpg(); }
  bool quarantined() const { return quarantined_; }
  bool ownerMatches(uint32_t id) const { return id && window_.ownerId == id; }
  bool busy() const { return tx_.active(); }
  bool publishing() const { return tx_.publishing(); }
  uint32_t eventSequence() const { return tx_.ticket.eventSequence; }
  bool healthyIrq()
  {
    EngineSink sink(*this);
    return hotplug_.healthyIrq(sink);
  }
  uint8_t displayState() const
  {
    if (quarantined_) return baldurdp::kDisconnected;
    if (status_ == EngineStatus::Pending || (busy() && tx_.stage != ModeTransaction::Stage::Prepared))
      return baldurdp::kPending;
    return isStreaming() ? baldurdp::kActive : baldurdp::kDisconnected;
  }
  uint8_t activeFormat() const
  {
    return displayState() == baldurdp::kActive ? uint8_t(plan_.format) : uint8_t(baldurdp::kInvalidFormat);
  }
  uint32_t preferredIndex() const
  {
    if (sameSink()) {
      for (size_t i = 0; i < modes_.count; ++i)
        if (modes_.modes[i] == content_.mode && allowedFormats(modes_.modes[i])) return uint32_t(i);
    }
    return uint32_t(modes_.preferredModeIndex(maxWidth_));
  }

  bool registerDisplay(baldurdp::Registration &r, uintptr_t length, uint32_t serviceId, uint32_t ownerId)
  {
    if (!validMessage(&r, length) || !r.callback || !r.context || !serviceId || !ownerId || r.ownerId ||
        r.reserved || r.flags || window_.ownerId || !baldurdp::validWindow(r) || quarantined_ ||
        level_ != EngineLevel::DpuScanout || useTpg()) return false;
    serviceId_ = serviceId;
    r.ownerId = ownerId;
    window_ = r;
    windowFetched_ = false;
    managed_ = true;
    return true;
  }

  bool unregisterDisplay(baldurdp::Registration &r, uintptr_t length)
  {
    if (!validMessage(&r, length) || r.callback || !ownerMatches(r.ownerId) || busy()) return false;
    if (dpuActive_ && plan_.registered) {
      if (!stopStreamKeepLink()) quarantine();
      else markPending();
    }
    r.flags = !windowFetched_ && !quarantined_ ? baldurdp::kMayRelease : 0u;
    if (windowFetched_ && window_.kind == baldurdp::kDynamicWindow) quarantine();
    window_ = {};
    content_ = {};
    if (!dpuActive_ && !quarantined_) releaseMapping();
    return true;
  }

  bool populateDisplayInfo(baldurdp::BaldurDpDisplayInfo &out, uintptr_t length, uint32_t ownerId) const
  {
    if (!validMessage(&out, length) || !ownerMatches(ownerId)) return false;
    fillDisplayInfo(out, generation_, displayState(), activeFormat(), activeModeIndex_, modes_, edid_, edidRaw_, edidBytes_);
    for (uint32_t i = 0; i < out.modeCount; ++i) {
      auto &m = out.modes[i];
      m.formatMask = allowedFormats(modes_.modes[i]);
      m.preferredFormat = (m.formatMask & 2u) ? baldurdp::kRgb10 : baldurdp::kRgb8;
    }
    return true;
  }

  // A registered window fixes base and capacity. A mode request names only a
  // trained timing and its exact pixel layout, never an arbitrary DMA address.
  bool applyModeRequest(const baldurdp::BaldurDpModeRequest &req, uintptr_t length,
                        baldurdp::Transaction &ticket, uintptr_t ticketLength, const PortQueue &events)
  {
    using namespace baldurdp;
    using Stage = ModeTransaction::Stage;
    if (!validMessage(&req, length) || ticketLength != sizeof(ticket) || !ownerMatches(req.ownerId) ||
        req.generation != generation_ || req.modeIndex >= modes_.count || req.format > kRgb10) {
      if (req.operation == kPrepare) {
        lastPrepareError_ = !validMessage(&req, length) ? "bad-msg"
                          : ticketLength != sizeof(ticket) ? "bad-ticket-len"
                          : !ownerMatches(req.ownerId) ? "owner-mismatch"
                          : req.generation != generation_ ? "gen-mismatch"
                          : req.modeIndex >= modes_.count ? "mode-oob"
                                                          : "bad-format";
      }
      return false;
    }
    const auto &mode = modes_.modes[req.modeIndex];
    const auto format = DpPixelFormat(req.format);
    if (req.operation == kPrepare) {
      const uint32_t seq = events.sequence();
      if (busy() || ticket.serviceId || ticket.ownerId || ticket.generation || ticket.serial ||
          ticket.eventSequence || ticket.flags || !events.permits(seq) || !hotplug_.hasTrainedLink() ||
          !linkPowered_ || quarantined_ || !(allowedFormats(mode) & dpFormatMask(format))) {
        lastPrepareError_ = busy() ? "busy"
                          : (ticket.serviceId || ticket.ownerId || ticket.generation || ticket.serial ||
                             ticket.eventSequence || ticket.flags) ? "dirty-ticket"
                          : !events.permits(seq) ? "event-pending"
                          : !hotplug_.hasTrainedLink() ? "untrained"
                          : !linkPowered_ ? "link-down"
                          : quarantined_ ? "quarantined"
                                         : "format-disallowed";
        return false;
      }
      ScanoutPlan candidate{};
      if (!prepareCandidate(mode, format, candidate) || !events.permits(seq)) {
        if (!events.permits(seq)) lastPrepareError_ = "event-raced";
        if (!dpuActive_) releaseMapping();
        return false;
      }
      lastPrepareError_ = "ok";
      previous_ = {plan_, activeModeIndex_, dpuActive_};
      const bool keep = sameSink() && content_.mode.horizontal.active == mode.horizontal.active &&
                        content_.mode.vertical.active == mode.vertical.active;
      if (!++serial_) ++serial_;
      ticket = {serviceId_, req.ownerId, generation_, seq, serial_, keep ? kMayPreserveFrame : 0u};
      tx_ = {Stage::Prepared, ticket, req.modeIndex, req.format};
      return true;
    }
    if (!tx_.matches(req, ticket)) return false;
    const bool ordered = publishing() || events.permits(ticket.eventSequence);
    if (req.operation == kAbort || req.operation == kDiscard)
      return finishFailure(ordered && req.operation == kAbort);
    if (!ordered || quarantined_) return false;
    if (req.operation == kQuiesce) {
      // On an unsuccessful Apply, a second Quiesce protects reconstruction of
      // the old pixels. It never replaces the original rollback snapshot.
      ScanoutPlan candidate{};
      if (!prepareCandidate(mode, format, candidate)) return false;
      const bool live = tx_.stage == Stage::Prepared && dpuActive_ && !plan_.registered &&
                        activeMode_ == mode && plan_.sameLayout(candidate) && plan_.disjoint(candidate);
      if (dpuActive_ && !live && !stopStreamKeepLink()) return quarantine();
      liveHandoff_ = live;
      tx_.stage = Stage::Quiesced;
      markPending();
      return ordered && (events.permits(ticket.eventSequence) || publishing());
    }
    if (req.operation == kApply) {
      if (tx_.stage != Stage::Quiesced || !baldur_display_smmu::current(permit_)) return false;
      scanout_ = scanoutFor(mode);
      registeredSource_ = true;
      tx_.stage = Stage::Applied;
      const bool ok = liveHandoff_ ? updateDpu13ScanoutLive(mode, format) :
                                     startVideoStream(activeLink_, mode, format);
      status_ = EngineStatus::Pending;
      candidateReady_ = ok;
      return ok && events.permits(ticket.eventSequence);
    }
    if (req.operation == kPublish) {
      if (tx_.stage != Stage::Applied || !candidateReady_ || !activeScanoutValid() ||
          !events.permits(ticket.eventSequence)) return false;
      tx_.stage = Stage::Publishing;
      return true;
    }
    if (req.operation != kCommit || !publishing() || !activeScanoutValid()) return false;
    commitActive(req.modeIndex);
    content_.mode = mode;
    content_.length = edidBytes_;
    content_.format = format;
    memcpy(content_.edid, edidRaw_, edidBytes_);
    return true;
  }

  void forceDisconnect()
  {
    const bool visible = hotplug_.hasTrainedLink() || busy();
    tx_ = {};
    content_ = {};
    EngineSink sink(*this);
    if (hotplug_.hasTrainedLink()) hotplug_.hpd(sink, false, false, 0);
    teardownHardware(true);
    clearReceiver();
    status_ = EngineStatus::Idle;
    if (visible) ++generation_;
  }

  // Zero-copy direct scan-out helpers (called under Sm8750Dp's serialized hardware lock).
  bool directSmmuActive() const { return directSmmu_.active(); }
  bool directScanActive() const { return directScanActive_; }

  bool directShow(uint32_t iova, uint32_t stride, uint32_t &frameOut)
  {
    if (!hal_ || !dpuActive_ || quarantined_ || !accessible() || !directSmmu_.active()) return false;
    frameOut = hal_->rdMdss(kIntf0 + kIntfFrameCount);
    (void)plan_.directShow(*hal_, iova, stride);
    directScanActive_ = true;
    directIova_ = iova;
    directStride_ = stride;
    return true;
  }

  bool directRestoreCopyFrame(uint32_t &frameOut)
  {
    if (!hal_ || !dpuActive_ || quarantined_ || !accessible()) return false;
    frameOut = hal_->rdMdss(kIntf0 + kIntfFrameCount);
    (void)plan_.directShow(*hal_, plan_.fb.fbIova, plan_.fb.fbStride);
    directScanActive_ = false;
    directIova_ = 0;
    directStride_ = 0;
    return true;
  }

  bool directLatchState(uint32_t &frame, bool &flushClear, uint32_t &reading) const
  {
    if (!hal_ || !dpuActive_ || !accessible()) return false;
    frame = hal_->rdMdss(kIntf0 + kIntfFrameCount);
    flushClear = plan_.directFlushClear(*hal_);
    reading = plan_.currentSrc0Addr(*hal_, 0);
    return true;
  }

  bool directInvalidateTlb()
  {
    if (!hal_ || !directSmmu_.active()) return false;
    BaldurDpSmmu::LockScope<Hal> guard(*hal_);
    return guard.held && directSmmu_.invalidate(*hal_);
  }

  bool pollDirectSmmuFault(uint64_t *farOut = nullptr, uint32_t *fsrOut = nullptr, uint32_t *fsynrOut = nullptr)
  {
    if (!hal_ || !directSmmu_.active()) return false;
    if (!directSmmu_.fault(*hal_, farOut, fsrOut, fsynrOut)) return false;
    ++directFaults_;
    return true;
  }

  void directPipeErrors(uint32_t &err0, uint32_t &err1) const
  {
    err0 = err1 = 0;
    if (hal_ && dpuActive_ && accessible()) plan_.pipeErrors(*hal_, err0, err1);
  }

  bool verifyDirectSmmu()
  {
    return ensureDirectSmmu();
  }

  // Read live clock/GDSC state without performing a single write.
  ClockGates readClockGates() const
  {
    ClockGates g{};
    if (!hal_) return g;
    g.gccDispAhb = hal_->rdGcc(kGccDispAhb);
    g.gccUsb30Gdsc = hal_->rdGcc(kGccUsb30Gdsc);
    g.gccUsb3PhyGdsc = hal_->rdGcc(kGccUsb3PhyGdsc);
    g.gccUsb3PhyAux = hal_->rdGcc(kGccUsb3PhyAux);
    g.gccUsb3PhyComAux = hal_->rdGcc(kGccUsb3PhyComAux);
    g.gccUsb3PhyPipe = hal_->rdGcc(kGccUsb3PhyPipe);
    g.tcsrUsb3Clkref = hal_->rdTcsr(kTcsrUsb3ClkrefEn);
    g.dispMdssGdsc = hal_->rdDispCc(kCcMdssGdsc);
    g.dispInt2Gdsc = hal_->rdDispCc(kCcInt2Gdsc);
    g.dispAhb = hal_->rdDispCc(kCcAhb);
    g.dispMdp = hal_->rdDispCc(kCcMdp);
    g.dispDpAux = hal_->rdDispCc(kCcDpAux);
    g.dispDpLink = hal_->rdDispCc(kCcDpLink);
    g.dispDpLinkIntf = hal_->rdDispCc(kCcDpLinkIntf);
    g.dispDpPixel0 = hal_->rdDispCc(kCcDpPixel0);
    return g;
  }

  // Level 1: strictly read-only hardware survey. Never writes MMIO or I2C and never loads unclocked blocks.
  SurveySnapshot survey()
  {
    SurveySnapshot s{};
    if (!hal_) return s;
    s.gates = readClockGates();

    if (s.gates.canAccessQmp()) {
      s.qmpRead = true;
      s.qmpPhyMode = hal_->rdQmp(kDpComPhyMode);
      s.qmpTypecCtrl = hal_->rdQmp(kDpComTypec);
      s.qmpResetOvrd = hal_->rdQmp(kDpComResetOvrd);
      s.qmpDpPhyPdCtl = hal_->rdQmp(kQmpDpPhy + kDpPhyPdCtl);
      s.qmpDpPhyMode = hal_->rdQmp(kQmpDpPhy + kDpPhyMode);
      s.qmpDpPhyStatus = hal_->rdQmp(kQmpDpPhy + kDpPhyStatus);
      s.qmpSerdesCmn = hal_->rdQmp(kQmpDpSerdes + kSerdesCmnStatus);
      s.qmpSerdesCReady = hal_->rdQmp(kQmpDpSerdes + kSerdesCReadyStatus);
      if (!phyDump_.bootValid) {
        phyDump_.bootValid = true;
        phyDump_.bootComMode = s.qmpPhyMode;
        phyDump_.bootComSwReset = hal_->rdQmp(kDpComSwReset);
        phyDump_.bootComPd = hal_->rdQmp(kDpComPowerDown);
        phyDump_.bootComTypec = s.qmpTypecCtrl;
        phyDump_.bootComOvrd = s.qmpResetOvrd;
        phyDump_.bootPhyCfg = hal_->rdQmp(kQmpDpPhy + kDpPhyCfg);
        phyDump_.bootPhyPd = s.qmpDpPhyPdCtl;
        phyDump_.bootPhyMode = s.qmpDpPhyMode;
        phyDump_.bootPhySt = s.qmpDpPhyStatus;
        phyDump_.bootSdCmn = s.qmpSerdesCmn;
        phyDump_.bootSdCReady = s.qmpSerdesCReady;
      }
    }

    if (s.gates.canAccessMdss()) {
      s.mdssRead = true;
      s.mdssHwRev = hal_->rdMdss(kMdssHwRev);
      s.mdpDpPhyIntfSel = hal_->rdMdss(kMdpTopDpPhyIntfSel);
      s.mdpRcgCfg = hal_->rdDispCc(kCcMdpRcg + kRcgCfg);
      s.pll0Mode = hal_->rdDispCc(kCcPll0Mode);
      s.pll0Opmode = hal_->rdDispCc(kCcPll0Opmode);
      s.pll0LVal = hal_->rdDispCc(kCcPll0LVal);
      s.pll0AlphaVal = hal_->rdDispCc(kCcPll0AlphaVal);
      s.pll0UserCtl = hal_->rdDispCc(kCcPll0UserCtl);
      s.mdpClkKhz = decodeMdpClkKhz(s.pll0LVal, s.pll0AlphaVal, s.pll0UserCtl, s.mdpRcgCfg);
      s.ctl0IntfActive = hal_->rdMdss(kCtl0 + kCtlIntfActive);
      s.ctl0PipeActive = hal_->rdMdss(kCtl0 + kCtlPipeActive);
      s.ctl1IntfActive = hal_->rdMdss(kCtl1 + kCtlIntfActive);
      s.ctl1PipeActive = hal_->rdMdss(kCtl1 + kCtlPipeActive);
      s.intf0TimingEn = hal_->rdMdss(kIntf0 + kIntfTimingEn);
      s.intf1FrameCount = hal_->rdMdss(kIntf1 + kIntfFrameCount);
      s.intf1Cfg2 = hal_->rdMdss(kIntf1 + kIntfConfig2);
      s.intf1Mux = hal_->rdMdss(kIntf1 + kIntfMux);
      s.pp0PpbFifo = hal_->rdMdss(kPp0 + kPpPpbFifoSize);
      s.vig0Addr = hal_->rdMdss(kVig0Rec0 + kRecSrc0Addr);
      s.vig0Stride = hal_->rdMdss(kVig0Rec0 + kRecYStride0) & 0xffffu;
      s.vig0Format = hal_->rdMdss(kVig0Rec0 + kRecSrcFormat);
      s.vig0Unpack = hal_->rdMdss(kVig0Rec0 + kRecUnpackPattern);
      s.vig0OpMode = hal_->rdMdss(kVig0Rec0 + kRecOpMode);
      s.vig1OutXy = hal_->rdMdss(kVig1Rec0 + kRecOutXy);
      s.lm1OpMode = hal_->rdMdss(kLm1 + kLmOpMode);
      s.vig0DangerLut = hal_->rdMdss(kVig0 + kSsppCmnDangerLut);
      s.vig0SafeLut = hal_->rdMdss(kVig0 + kSsppCmnSafeLut);
      s.vig0Creq0 = hal_->rdMdss(kVig0 + kSsppCmnCreqLut0);
      s.vig0Creq1 = hal_->rdMdss(kVig0 + kSsppCmnCreqLut1);
      s.vig0QosCtrl = hal_->rdMdss(kVig0 + kSsppCmnQosCtrl);
      s.vbifRdLim0 = hal_->rdVbif(kVbifInRdLimConf0);
      s.vbifRdLim1 = hal_->rdVbif(kVbifInRdLimConf0 + 4u);
      s.vbifMem0 = hal_->rdVbif(kVbifOutAxiAmemtypeConf0);
      s.vbifQosRp0 = hal_->rdVbif(kVbifQosRpRemapBase);
    }
    s.smmu = probeDisplaySmmu();

    if (s.gates.canAccessDpCore()) {
      s.dpCoreRead = true;
      s.dpHwVersion = hal_->rdDpAhb(kAhbHwVersion);
      s.dpIntrStatus = hal_->rdDpAhb(kAhbIntrStatus);
      s.dpHpdIntStatus = hal_->rdDpAux(kAuxHpdIntStatus);
      s.dpAuxStatus = hal_->rdDpAux(kAuxStatus);
    }

    if (s.gates.canAccessDpLink()) {
      s.dpLinkRead = true;
      s.dpMainlinkCtrl = hal_->rdDpLink(kLinkMainlinkCtrl);
      s.dpMainlinkReady = hal_->rdDpLink(kLinkMainlinkReady);
    }

    fsa4480Probe(*hal_, s.fsa);
    survey_ = s;
    fsa_ = s.fsa;
    if (level_ == EngineLevel::Survey) status_ = EngineStatus::SurveyOnly;
    return s;
  }

  // Handle one decoded PMIC-GLINK 0x800c/0x16 port notification on connector 0.
  EngineStatus handlePortEvent(const PortEvent &ev)
  {
    if (!ev.valid || ev.port != 0) return status_;
    const bool wasStreaming = displayState() != baldurdp::kDisconnected;
    const uint32_t prevStarts = streamStartCount_;
    const PortStep step = portStep(port_, ev);

    if (quarantined_) return status_ = EngineStatus::StreamFailed;
    if (level_ == EngineLevel::Disabled) return EngineStatus::Idle;
    if (level_ == EngineLevel::Survey) {
      survey();
      return status_;
    }

    // Unplug, DP altmode exit, or pin change: tear down cleanly first.
    const bool leavingDp = !port_.dp || !port_.hpd || (step.changes & (kChDpExit | kChDetach | kChHpdDown));
    const bool pinOrOrientChanged = (step.changes & (kChPin | kChOrientation | kChMux)) != 0;
    if (leavingDp || pinOrOrientChanged) content_ = {};
    if (leavingDp) {
      teardownHardware(true);
      if (level_ >= EngineLevel::LinkStream) {
        EngineSink sink(*this);
        hotplug_.hpd(sink, false, false, 0);
      }
      clearReceiver();
      status_ = EngineStatus::Idle;
      if (wasStreaming) ++generation_;
      return status_;
    }
    if (pinOrOrientChanged && (auxReady_ || linkPowered_)) {
      teardownHardware(false);
      if (level_ >= EngineLevel::LinkStream) {
        EngineSink sink(*this);
        hotplug_.hpd(sink, false, false, 0);
      }
    }

    const PinInfo pin = pinInfo(port_.pin);
    if (!pin.supported || port_.orientation > 1 || port_.mux != (pin.lanes == 4 ? kMuxDp4 : kMuxUsb3Dp)) {
      clearReceiver();
      status_ = EngineStatus::UnsupportedPin;
      if (wasStreaming) ++generation_;
      return status_;
    }

    // Level 2: FSA4480 SBU + QMP AUX + DP AUX DPCD/EDID read-only bring-up.
    if (level_ == EngineLevel::AuxEdid) {
      if (auxReady_ && !(step.changes & (kChHpdUp | kChIrqHpd | kChPin | kChOrientation))) return status_;
      return bringupAuxAndEdid(pin);
    }

    // Level 3 / Level 4: full link training + stream (+ TPG or DPU 13.0 INTF0).
    if (!auxReady_) {
      const EngineStatus auxSt = prepareAuxHardware(pin);
      if (auxSt != EngineStatus::AuxEdidReady) {
        teardownHardware(true);
        status_ = auxSt;
        if (wasStreaming) ++generation_;
        return status_;
      }
    }

    EngineSink sink(*this);
    const bool isIrq = (step.changes & kChIrqHpd) != 0 && !(step.changes & (kChHpdUp | kChPin | kChOrientation));
    if (!wasStreaming || pinOrOrientChanged) {
      trainDiag_ = {};
    }
    DpHotplugStatus hp = DpHotplugStatus::Disconnected;
    inTrainRetry_ = false;
    for (unsigned attempt = 0;; ++attempt) {
      lastPhyStage_ = 0;
      lastStreamStage_ = 0;
      hp = hotplug_.hpd(sink, true, attempt == 0 ? isIrq : false, pin.lanes);
      if (hp == DpHotplugStatus::Active || hp == DpHotplugStatus::Pending) break;
      // Auto-retry TrainFailed on non-IRQ plug when QMP PLL itself locked cleanly (lastPhyStage_ == 0).
      // Downgrade EQ pattern TPS4 -> TPS3 -> TPS2 if CR passed and EQ failed (matches stock dp_ctrl_on).
      if (hp != DpHotplugStatus::TrainFailed || isIrq || lastPhyStage_ != 0) break;
      uint8_t nextEqFallback = trainDiag_.eqFallback;
      unsigned maxRetries = 1u;
      if (trainDiag_.sawEq) {
        if (caps_.eqPattern == DpTrainingPattern::Tps4 && caps_.tps3 && nextEqFallback == 0u) {
          nextEqFallback = 3u;
          maxRetries = 2u;
        } else if (caps_.eqPattern != DpTrainingPattern::Tps2 && nextEqFallback != 2u) {
          nextEqFallback = 2u;
          maxRetries = 2u;
        }
      }
      if (attempt >= maxRetries) break;
      teardownHardware(false);
      hotplug_.hpd(sink, false, false, 0);
      trainDiag_.resetForRetry(nextEqFallback);
      inTrainRetry_ = true;
      hal_->delayUs(50000);
      const EngineStatus retryAux = prepareAuxHardware(pin);
      if (retryAux != EngineStatus::AuxEdidReady) {
        inTrainRetry_ = false;
        teardownHardware(true);
        status_ = retryAux;
        if (wasStreaming) ++generation_;
        return status_;
      }
    }
    inTrainRetry_ = false;
    lastHotplugStatus_ = hp;
    lastEdidStatus_ = edidBytes_ ? parseEdid(edidRaw_, edidBytes_, edid_) : EdidStatus::InvalidSize;
    if (edidBytes_) sound_.look(edidRaw_, edidBytes_);
    if (hp != DpHotplugStatus::Active && hp != DpHotplugStatus::Pending) {
      clearReceiver();
      teardownHardware(true);
      // Reset DpHotplug to Disconnected so a subsequent HPD=1 retries cleanly instead of staying stuck in TrainFailed.
      hotplug_.hpd(sink, false, false, 0);
      switch (hp) {
        case DpHotplugStatus::EdidAuxError: status_ = EngineStatus::AuxError; break;
        case DpHotplugStatus::BadEdid:
        case DpHotplugStatus::NoMode: status_ = EngineStatus::EdidError; break;
        case DpHotplugStatus::StreamFailed:
          if (status_ != EngineStatus::DpuConflict) status_ = EngineStatus::StreamFailed;
          break;
        default: status_ = EngineStatus::TrainFailed; break;
      }
      if (wasStreaming) ++generation_;
      return status_;
    }

    if (!wasStreaming || streamStartCount_ != prevStarts) {
      activeLink_ = hotplug_.link();
      modes_ = hotplug_.modes();
      activeModeIndex_ = hp == DpHotplugStatus::Pending ? baldurdp::kKeepActiveMode : hotplug_.firstModeIndex();
      activeMode_ = hp == DpHotplugStatus::Pending ? DpExternalTiming{} : modes_.modes[activeModeIndex_];
      if (!sameSink()) content_ = {};
      ++generation_;
    }
    return status_;
  }

  // Explicitly tear down all DP hardware (safe on shutdown, unplug, or error recovery).
  void teardownHardware(bool restoreFsaToUsb)
  {
    if (!hal_) return;
    sound_.stop(*hal_, readClockGates().canAccessDpLink(), restoreFsaToUsb);
    if (quarantined_ || !disableDpu13Scanout()) {
      quarantine();
      return;
    }

    const ClockGates g = readClockGates();
    if (g.canAccessDpP0()) {
      hal_->wrDpP0(kP0TpgMain, 0u);
      hal_->wrDpP0(kP0BistEnable, 0u);
      if (restoreFsaToUsb) {
        // Full unplug: clear DP_P0 TIMING_ENGINE_EN (incl. BIT 8) and widebus back to cold-boot 0.
        hal_->wrDpP0(kP0TimingEngineEn, 0u);
        const uint32_t intfCfg = hal_->rdDpP0(kP0IntfConfig);
        hal_->wrDpP0(kP0IntfConfig, intfCfg & ~kP0IntfWideBus);
      } else {
        // Retry / interim teardown: clear only TPG/BIST bit 0; preserve BIT(8) matching stock msm_drm.ko.
        const uint32_t te = hal_->rdDpP0(kP0TimingEngineEn);
        hal_->wrDpP0(kP0TimingEngineEn, te & ~1u);
      }
    }
    tpgActive_ = false;

    if (g.canAccessDpLink()) {
      if (linkPowered_) {
        if (!pushIdle() && xinPending_) { quarantine(); return; }
      }
      hal_->wrDpLink(kLinkStateCtrl, 0u);
      const uint32_t ml = hal_->rdDpLink(kLinkMainlinkCtrl);
      hal_->wrDpLink(kLinkMainlinkCtrl, ml & ~kMainlinkEnable);
    }

    if (xinPending_ && (!g.canAccessDpLink() || !releaseExperimentalXins())) { quarantine(); return; }
    releaseMapping();
    if (g.canAccessDpCore()) {
      const uint32_t auxCtrl = hal_->rdDpAux(kAuxCtrl);
      hal_->wrDpAux(kAuxCtrl, auxCtrl & ~kAuxCtrlEnable);
      hal_->wrDpAhb(kAhbIntrStatus, 0u);
      hal_->wrDpAhb(kAhbIntrStatus2, 0u);
    }

    // Park PIXEL0 and LINK RCGs back onto BI_TCXO BEFORE disabling child CBCRs and BEFORE powering off
    // QMP DP PHY (matches Linux clk_rcg2_shared_disable & stock dp_power_park_clocks so CMD_UPDATE
    // handshakes while both old PLL and branch clocks are live; never touch MDSS/MDP or USB clocks).
    if (g.mdssGdscOn()) {
      if (enabledPixel0Clk_ || g.dpPixel0On()) {
        phyDump_.pixel0RcgParkOk = parkDispRcgToTcxo(kCcDpPixel0Rcg);
        disableDispCbcr(kCcDpPixel0);
        enabledPixel0Clk_ = false;
      }
      if (enabledLinkClks_ || g.dpLinkIntfOn() || g.dpLinkOn()) {
        phyDump_.linkRcgParkOk = parkDispRcgToTcxo(kCcDpLinkRcg);
        disableDispCbcr(kCcDpLinkIntf);
        disableDispCbcr(kCcDpLink);
        enabledLinkClks_ = false;
      }
      if (enabledAuxClk_) {
        disableDispCbcr(kCcDpAux);
        enabledAuxClk_ = false;
      }
    }

    if (g.canAccessQmp() && qmpDpPowered_) {
      // Park QMP DP TX lane drivers & PHY/SerDes reset state machines BEFORE powering down so
      // subsequent replugs start with identical cold-boot TX/PHY state.
      parkQmpDpTxLanes();
      hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x00u);
      hal_->wrQmp(kQmpDpSerdes + kSerdesResetSmCntrl, 0x00u);
      hal_->wrQmp(kQmpDpPhy + kDpPhyPdCtl, kPdPoweredOff);
      // Release DP reset override mux back to DP0 DP_PHY_CTRL (preserve USB3 bits [3:2]).
      const uint32_t ovrd = hal_->rdQmp(kDpComResetOvrd);
      hal_->wrQmp(kDpComResetOvrd, ovrd & ~(kOvrdDpReset | kOvrdDpResetMux));
      qmpDpPowered_ = false;
    }
    // On full unplug or failure from 4-lane DP-only mode (2), restore USB3-only (1); keep USB3+DP combo (3) untouched.
    if (restoreFsaToUsb && g.canAccessQmp() && hal_->rdQmp(kDpComPhyMode) == kMuxDp4) {
      hal_->wrQmp(kDpComPhyMode, kDpComModeUsb3);
    }

    if (restoreFsaToUsb && fsaSwitchedToDp_) {
      const Fsa4480Plan usbPlan = fsa4480Plan(false, 0, 0);
      Fsa4480Snapshot after{};
      fsa4480Apply(*hal_, usbPlan, after);
      fsa_ = after;
      fsaSwitchedToDp_ = false;
    }

    auxReady_ = false;
    sinkD0Woken_ = false;
    linkPowered_ = false;
    trainedPhyRateKhz_ = 0;
    trainedPhyLanes_ = 0;
    activeLink_ = {};
    activeMode_ = {};
    activeModeIndex_ = baldurdp::kKeepActiveMode;
  }

  // Hardware DP AUX transaction (native or I2C-over-AUX) with live clock-gate enforcement.
  DpAuxStatus dpAuxTransfer(bool native, bool isRead, uint32_t address, uint8_t *buf, size_t size,
                            bool noSendAddr = false, bool noSendStop = false)
  {
    if (!hal_ || !buf || !size || (native && size > 16) || (!native && size > 128)) return DpAuxStatus::IoError;
    if (!readClockGates().canAccessDpCore()) return DpAuxStatus::IoError;

    // Pack 4-byte command header + optional write payload into AUX FIFO.
    uint8_t hdr[4];
    hdr[0] = uint8_t(((address >> 16) & 0x0fu) | (isRead ? 0x10u : 0x00u));
    hdr[1] = uint8_t((address >> 8) & 0xffu);
    hdr[2] = uint8_t(address & 0xffu);
    hdr[3] = uint8_t((size - 1u) & 0xffu);

    const size_t txBytes = isRead ? 4u : (4u + size);
    for (size_t i = 0; i < txBytes; ++i) {
      const uint8_t byte = i < 4u ? hdr[i] : buf[i - 4u];
      uint32_t word = (uint32_t(byte) << kAuxDataShift) & kAuxDataMask;
      word |= kAuxDataWrite;
      if (i == 0) word |= kAuxDataIndexWrite;
      hal_->wrDpAux(kAuxDataReg, word);
    }

    hal_->wrDpAux(kAuxTransCtrl, 0u);
    clearAuxPhyInterrupts();

    // Clear any stale AUX status bits before launching GO.
    const uint32_t stale = hal_->rdDpAhb(kAhbIntrStatus) & kIntrStatus1Events;
    if (stale) hal_->wrDpAhb(kAhbIntrStatus, stale << kIntrStatus1AckShift);

    uint32_t trans = kAuxTransGo;
    if (!native) {
      trans |= kAuxTransI2c;
      if (noSendAddr) trans |= kAuxTransNoSendAddr;
      if (noSendStop) trans |= kAuxTransNoSendStop;
    }
    hal_->wrDpAux(kAuxTransCtrl, trans);

    // Poll REG_DP_INTR_STATUS for completion (up to 25 ms in 50 us increments).
    uint32_t intr = 0;
    for (unsigned poll = 0; poll < 500; ++poll) {
      intr = hal_->rdDpAhb(kAhbIntrStatus) & kIntrStatus1Events;
      if (intr) break;
      hal_->delayUs(50);
    }
    if (!intr) {
      resetDpAuxController();
      return DpAuxStatus::Timeout;
    }
    hal_->wrDpAhb(kAhbIntrStatus, intr << kIntrStatus1AckShift);

    // A DONE indication can accompany WRONG_DATA_CNT. In either case GO
    // belongs to this transaction and must not be inherited by the next one.
    hal_->wrDpAux(kAuxTransCtrl, trans & ~kAuxTransGo);
    if (intr & kIntrAuxError) {
      clearAuxPhyInterrupts();
      return DpAuxStatus::IoError;
    }
    if (intr & kIntrTimeout) {
      resetDpAuxController();
      return DpAuxStatus::Timeout;
    }
    if (intr & (kIntrNackDefer | kIntrWrongAddr)) return DpAuxStatus::Nack;
    if (!native && (intr & kIntrI2cNack)) return DpAuxStatus::Nack;
    if (!native && (intr & kIntrI2cDefer)) {
      return (intr & kIntrAuxXferDone) ? DpAuxStatus::Nack : DpAuxStatus::Defer;
    }
    if (intr & kIntrWrongDataCnt) return DpAuxStatus::ShortTransfer;
    if (!(intr & kIntrAuxXferDone)) return DpAuxStatus::IoError;

    if (!isRead) return DpAuxStatus::Ack;

    // Validate the whole indexed response before publishing even its first byte.
    uint8_t reply[128];
    hal_->wrDpAux(kAuxDataReg, kAuxDataIndexWrite | kAuxDataRead);
    (void)hal_->rdDpAux(kAuxDataReg); // dummy header word
    bool complete = true;
    for (size_t i = 0; i < size; ++i) {
      const uint32_t word = hal_->rdDpAux(kAuxDataReg);
      if (((word >> kAuxDataIndexShift) & 0xffu) != i) complete = false;
      reply[i] = uint8_t((word >> kAuxDataShift) & 0xffu);
    }
    if (!complete) return DpAuxStatus::ShortTransfer;
    memcpy(buf, reply, size);
    return DpAuxStatus::Ack;
  }

  // Read one 16-byte EDID chunk via E-DDC I2C-over-AUX (segment 0x30 when offset >= 256, address 0x50).
  DpAuxStatus readEdidChunk(size_t offset, uint8_t *buf, size_t size)
  {
    if (!buf || !size || size > 16 || offset + size > kEdidMaxBlocks * kEdidBlockBytes) return DpAuxStatus::IoError;
    const uint8_t seg = uint8_t(offset / 256u);
    uint8_t offByte = uint8_t(offset & 0xffu);
    if (seg) {
      uint8_t segByte = seg;
      const DpAuxStatus st = dpAuxTransfer(false, false, 0x30u, &segByte, 1, true, true);
      if (st != DpAuxStatus::Ack) return st;
    }
    const DpAuxStatus wrSt = dpAuxTransfer(false, false, 0x50u, &offByte, 1, true, true);
    if (wrSt != DpAuxStatus::Ack) return wrSt;
    return dpAuxTransfer(false, true, 0x50u, buf, size, true, false);
  }

 private:
  bool useTpg() const { return tpg_ || level_ == EngineLevel::LinkStream; }
  uint32_t liveMdpClock() const
  {
    if (!hal_ || !readClockGates().mdssGdscOn()) return 0;
    return decodeMdpClkKhz(hal_->rdDispCc(kCcPll0LVal), hal_->rdDispCc(kCcPll0AlphaVal),
                           hal_->rdDispCc(kCcPll0UserCtl), hal_->rdDispCc(kCcMdpRcg + kRcgCfg));
  }

  void clearReceiver()
  {
    caps_ = {};
    edid_ = {};
    edidBytes_ = 0;
    modes_ = DpExternalModes{};
    sound_.resetOffer();
  }

  bool sameSink() const
  {
    return content_.length && content_.length == edidBytes_ &&
           !memcmp(content_.edid, edidRaw_, edidBytes_);
  }

  uint8_t allowedFormats(const DpExternalTiming &mode) const
  {
    const uint32_t w = mode.horizontal.active, h = mode.vertical.active;
    if (!baldurdp::validFrame(window_, w, h, baldurdp::alignedStride(w))) return 0;
    return window_.kind == baldurdp::kReservedWindow && rgb10Enabled() ?
        mode.formatMask : uint8_t(mode.formatMask & dpFormatMask(DpPixelFormat::Rgb8));
  }

  ScanoutConfig scanoutFor(const DpExternalTiming &mode) const
  {
    return {uint32_t(window_.base), mode.horizontal.active, mode.vertical.active,
            baldurdp::alignedStride(mode.horizontal.active)};
  }

  bool accessible() const
  {
    if (!hal_ || !hal_->displayAccessible()) return false;
    const ClockGates g = readClockGates();
    return g.canAccessMdss() && g.mdssMdpOn();
  }

  bool quarantine()
  {
    quarantined_ = true;
    status_ = EngineStatus::StreamFailed;
    return false;
  }

  void releaseMapping()
  {
    if (quarantined_ || dpuActive_) return;
    baldur_display_smmu::release(permit_);
    mapping_ = {};
  }

  bool validateMapping(const ScanoutPlan &plan, DpMappingProof &out)
  {
    using namespace baldur_display_smmu;
    if (quarantined_) {
      lastPrepareError_ = "smmu-quarantined";
      return false;
    }
    if (!accessible()) {
      lastPrepareError_ = "mdss-inaccessible";
      return false;
    }
    if (permit_.kind == Permit::Kind::none && !acquireRead(permit_)) {
      lastPrepareError_ = "smmu-permit-busy";
      return false;
    }
    const char *why = "smmu-prove";
    if (!proveDpMapping(*hal_, permit_, plan.fb.fbIova, uint64_t(plan.fb.fbIova) + plan.bytes, out, &why)) {
      lastPrepareError_ = why ? why : "smmu-prove";
      return false;
    }
    for (const auto &entry : out.routes.streams) {
      if (entry.bank.fsr & kSmmuFsrFaults) {
        lastPrepareError_ = "smmu-fsr-fault";
        return false;
      }
    }
    return true;
  }

  bool makePlan(const DpExternalTiming &mode, DpPixelFormat format, bool dual,
                ScanoutConfig fb, bool registered, ScanoutPlan &result)
  {
    if (!accessible() || quarantined_) return false;
    const auto info = dpPixelFormatInfo(format);
    result = {};
    result.fb = fb;
    result.dual = dual;
    result.format = format;
    result.registered = registered;
    result.srcFormat = info.srcFormat;
    result.unpack = info.unpack;
    const uint64_t size = uint64_t(fb.fbStride) * fb.fbHeight;
    if (registered) {
      if (!(allowedFormats(mode) & dpFormatMask(format)) || fb.fbIova != window_.base ||
          !baldurdp::validFrame(window_, fb.fbWidth, fb.fbHeight, fb.fbStride)) return false;
      result.bytes = window_.kind == baldurdp::kReservedWindow ? window_.bytes : size;
      result.experimental = format == DpPixelFormat::Rgb10 ||
          (window_.kind == baldurdp::kReservedWindow && sameSink() && content_.format == DpPixelFormat::Rgb10);
    } else {
      if (format != DpPixelFormat::Rgb8) return false;
      if (fb.fbIova == kDefaultSplashFb) {
        const uint32_t addr = hal_->rdMdss(kVig0Rec0 + kRecSrc0Addr);
        const uint32_t stride = hal_->rdMdss(kVig0Rec0 + kRecYStride0) & 0xffffu;
        result.srcFormat = hal_->rdMdss(kVig0Rec0 + kRecSrcFormat);
        result.unpack = hal_->rdMdss(kVig0Rec0 + kRecUnpackPattern);
        if (addr < kSplashRegionBase || addr >= kSplashRegionEnd || (addr & 63u) ||
            (result.srcFormat != 0x000236ffu && result.srcFormat != info.srcFormat) ||
            result.unpack != info.unpack) return false;
        result.fb.fbIova = addr;
        result.fb.fbStride = stride;
      }
      const uint64_t base = result.fb.fbIova;
      result.bytes = uint64_t(result.fb.fbStride) * result.fb.fbHeight;
      if (base == baldurdp::kReservedBase && result.bytes <= baldurdp::kReservedBytes)
        result.bytes = baldurdp::kReservedBytes;
      else if (base < kSplashRegionBase || base >= kSplashRegionEnd || result.bytes > kSplashRegionEnd - base ||
               (base & 63u)) return false;
    }
    return result.layout(mode.horizontal.active, mode.vertical.active);
  }

  bool ensureDirectSmmu()
  {
    using namespace baldur_display_smmu;
    if (!directTablePa_ || !hal_ || !hal_->hasSmmu() || quarantined_) return false;
    if (directSmmu_.active() && !directNeedReverify_) {
      bool faulted = false;
      if (directSmmu_.verifyLive(*hal_, directTablePa_, &faulted)) return true;
      if (faulted) {
        ++directFaults_;
        directSmmu_.on = false;
        directSmmu_.why = "the context bank has a pending fault";
        return false;
      }
    }
    bool ok = false;
    if (permit_.kind == Permit::Kind::read) {
      if (!upgrade(permit_)) return false;
      ok = directSmmu_.verifyOrReenable(*hal_, directTablePa_, directNeedReverify_);
      downgrade(permit_);
    } else if (permit_.kind == Permit::Kind::none) {
      WriteGuard guard;
      if (!guard) return false;
      ok = directSmmu_.verifyOrReenable(*hal_, directTablePa_, directNeedReverify_);
    } else {
      ok = directSmmu_.verifyOrReenable(*hal_, directTablePa_, directNeedReverify_);
    }
    if (ok) directNeedReverify_ = false;
    return ok;
  }

  void startSoundIfReady()
  {
    if (!hal_ || sound_.mode == DpAudioMode::Off || useTpg() || status_ != EngineStatus::StreamingDpu) return;
    if (edidBytes_) sound_.look(edidRaw_, edidBytes_);
    char name[32]{};
    extractEdidProductName(edidRaw_, edidBytes_, name);
    (void)sound_.start(*hal_, readClockGates().canAccessDpLink(), activeLink_.rateKhz, activeLink_.lanes,
                       name, edid_.manufacturer, edid_.productCode);
  }

  bool prepareCandidate(const DpExternalTiming &mode, DpPixelFormat format, ScanoutPlan &next)
  {
    if (directEnabled_ && directTablePa_ && !useTpg()) (void)ensureDirectSmmu();
    DpStreamParameters stream{};
    DpMappingProof proof{};
    if (!computeDpStream(mode, activeLink_, format, false, liveMdpClock(), stream)) {
      lastPrepareError_ = "stream-params";
      return false;
    }
    if (!makePlan(mode, format, stream.dualLm, scanoutFor(mode), true, next)) {
      lastPrepareError_ = "make-plan";
      return false;
    }
    if (!validateMapping(next, proof)) return false;
    if (!routeAvailable(*hal_, dpuActive_ ? &plan_ : nullptr, next, &lastRouteFailMask_)) {
      lastPrepareError_ = "route-busy";
      return false;
    }
    lastRouteFailMask_ = 0u;
    return true;
  }

  bool prepareScanout(const DpExternalTiming &mode, DpPixelFormat format, bool dual)
  {
    if (directEnabled_ && directTablePa_ && !useTpg()) (void)ensureDirectSmmu();
    ScanoutPlan next{};
    if (!makePlan(mode, format, dual, scanout_, registeredSource_, next) ||
        !validateMapping(next, mapping_)) return false;
    if (!routeAvailable(*hal_, nullptr, next, &lastRouteFailMask_)) {
      status_ = EngineStatus::DpuConflict;
      return false;
    }
    lastRouteFailMask_ = 0u;
    plan_ = next;
    return true;
  }

  void markPending()
  {
    status_ = EngineStatus::Pending;
    activeMode_ = {};
    activeModeIndex_ = baldurdp::kKeepActiveMode;
    hotplug_.setStreamActive(false);
    lastHotplugStatus_ = hotplug_.status();
  }

  void commitActive(uint32_t index)
  {
    tx_ = {};
    candidateReady_ = false;
    activeModeIndex_ = index;
    activeMode_ = modes_.modes[index];
    lastActive_ = candidate_;
    status_ = EngineStatus::StreamingDpu;
    hotplug_.setStreamActive(true);
    lastHotplugStatus_ = hotplug_.status();
    startSoundIfReady();
  }

  bool finishFailure(bool canRestore)
  {
    if (canRestore && !quarantined_) {
      if (tx_.stage == ModeTransaction::Stage::Prepared) {
        tx_ = {};
        if (!dpuActive_) releaseMapping();
        return true;
      }
      if (dpuActive_ && !stopStreamKeepLink()) quarantine();
      if (!quarantined_ && previous_.active && previous_.index < modes_.count && linkPowered_) {
        const auto &old = modes_.modes[previous_.index];
        scanout_ = previous_.plan.fb;
        registeredSource_ = previous_.plan.registered;
        if ((old.formatMask & dpFormatMask(previous_.plan.format)) &&
            startVideoStream(activeLink_, old, previous_.plan.format)) {
          commitActive(previous_.index);
          return true;
        }
      }
    }
    forceDisconnect();
    return false;
  }

  // Adapter connecting BaldurDpEngine hardware operations into the verified DpHotplug state machine.
  struct EngineSink {
    BaldurDpEngine &eng;
    explicit EngineSink(BaldurDpEngine &e) : eng(e) {}

    DpAuxStatus auxRead(uint32_t address, uint8_t *bytes, size_t size)
    {
      if (address == 0) eng.clearReceiver();
      if (address == 0 && !eng.inTrainRetry_ && eng.trainDiag_.attempts > 0u) {
        eng.trainDiag_ = {};
      }
      if (address == 0 && !eng.auxReady_) {
        const PinInfo pin = pinInfo(eng.port_.pin);
        if (!pin.supported || eng.prepareAuxHardware(pin) != EngineStatus::AuxEdidReady) return DpAuxStatus::IoError;
      }
      const DpAuxStatus st = eng.dpAuxTransfer(true, true, address, bytes, size);
      if (st != DpAuxStatus::Ack) {
        if (eng.trainDiag_.auxErrors < 255u) ++eng.trainDiag_.auxErrors;
        eng.trainDiag_.lastAuxStatus = uint8_t(st);
        return st;
      }
      if (address == 0x0202u && size == 6u) {
        if (!eng.trainDiag_.hasFirstStatus) {
          memcpy(eng.trainDiag_.firstStatus, bytes, 6u);
          eng.trainDiag_.hasFirstStatus = true;
        }
        memcpy(eng.trainDiag_.lastStatus, bytes, 6u);
        eng.trainDiag_.hasLastStatus = true;
        if (eng.trainDiag_.lastLanes &&
            dp_train_detail::allLanesHaveStatus(bytes, eng.trainDiag_.lastLanes, dp_train_detail::kCrDone)) {
          eng.trainDiag_.crEverPassed = true;
        }
      }
      return st;
    }
    DpAuxStatus auxWrite(uint32_t address, const uint8_t *bytes, size_t size)
    {
      const DpAuxStatus st = eng.dpAuxTransfer(true, false, address, const_cast<uint8_t *>(bytes), size);
      if (st != DpAuxStatus::Ack) {
        if (eng.trainDiag_.auxErrors < 255u) ++eng.trainDiag_.auxErrors;
        eng.trainDiag_.lastAuxStatus = uint8_t(st);
      }
      return st;
    }
    DpAuxStatus readEdid(size_t offset, uint8_t *bytes, size_t size)
    {
      if (offset == 0) {
        memset(eng.edidRaw_, 0, sizeof(eng.edidRaw_));
        eng.edidBytes_ = 0;
      }
      const DpAuxStatus st = eng.readEdidChunk(offset, bytes, size);
      if (st == DpAuxStatus::Ack && offset + size <= sizeof(eng.edidRaw_)) {
        memcpy(eng.edidRaw_ + offset, bytes, size);
        if (offset + size > eng.edidBytes_) eng.edidBytes_ = uint32_t(offset + size);
      }
      return st;
    }
    bool setPhy(uint32_t rateKhz, unsigned lanes, unsigned swing, unsigned preemphasis)
    {
      eng.trainDiag_.valid = true;
      if (eng.trainDiag_.firstRateKhz == 0u) {
        eng.trainDiag_.firstRateKhz = rateKhz;
        eng.trainDiag_.firstLanes = uint8_t(lanes);
      }
      if (eng.trainDiag_.lastRateKhz != rateKhz || eng.trainDiag_.lastLanes != lanes) {
        if (eng.trainDiag_.attempts < 255u) ++eng.trainDiag_.attempts;
      }
      eng.trainDiag_.lastRateKhz = rateKhz;
      eng.trainDiag_.lastLanes = uint8_t(lanes);
      eng.trainDiag_.lastSwing = uint8_t(swing);
      eng.trainDiag_.lastPre = uint8_t(preemphasis);
      return eng.configurePhyAndLinkClocks(rateKhz, lanes, {swing, preemphasis});
    }
    void setPattern(DpTrainingPattern pattern)
    {
      eng.trainDiag_.lastPattern = uint8_t(pattern);
      if (pattern == DpTrainingPattern::Tps1) eng.trainDiag_.sawTps1 = true;
      if (pattern >= DpTrainingPattern::Tps2) eng.trainDiag_.sawEq = true;
      eng.setTrainingPattern(pattern);
    }
    void delayUs(unsigned us) { eng.hal_->delayUs(us); }
    DpReceiverCaps selectReceiverCaps(const DpReceiverCaps &caps)
    {
      eng.caps_ = caps;
      if (caps.revision >= 0x11u && !eng.sinkD0Woken_) eng.wakeSinkD0();
      auto effective = caps;
      if (eng.trainDiag_.eqFallback == 3u && caps.eqPattern == DpTrainingPattern::Tps4)
        effective.eqPattern = caps.tps3 ? DpTrainingPattern::Tps3 : DpTrainingPattern::Tps2;
      if (eng.trainDiag_.eqFallback == 2u) effective.eqPattern = DpTrainingPattern::Tps2;
      return effective;
    }
    DpStreamPolicy streamPolicy() const
    {
      DpStreamPolicy policy{};
      policy.useTpg = eng.useTpg();
      policy.allowRgb10 = eng.rgb10_ && eng.managed_ && !policy.useTpg;
      policy.mdpClkKhz = eng.liveMdpClock();
      policy.maxWidth = eng.maxWidth_;
      return policy;
    }
    DpHotplugStatus startStream(DpLink link, const DpExternalTiming &mode)
    {
      if (eng.managed_ && !eng.useTpg()) {
        // An IOAV producer may register after training. Never scan its
        // window before it has drained jobs and prepared the pixel layout.
        eng.status_ = EngineStatus::Pending;
        ++eng.streamStartCount_;
        return DpHotplugStatus::Pending;
      }
      return eng.startVideoStream(link, mode, DpPixelFormat::Rgb8) ?
          DpHotplugStatus::Active : DpHotplugStatus::StreamFailed;
    }
    void teardown() { eng.teardownHardware(false); }
  };

  bool enableDispCbcr(uint32_t reg)
  {
    const uint32_t v = hal_->rdDispCc(reg);
    hal_->wrDispCc(reg, v | kCbcrClkEn);
    for (unsigned i = 0; i < 200; ++i) {
      if ((hal_->rdDispCc(reg) & kCbcrClkOff) == 0) return true;
      hal_->delayUs(5);
    }
    return false;
  }

  void disableDispCbcr(uint32_t reg)
  {
    const uint32_t v = hal_->rdDispCc(reg);
    hal_->wrDispCc(reg, v & ~kCbcrClkEn);
    for (unsigned i = 0; i < 100; ++i) {
      if (hal_->rdDispCc(reg) & kCbcrClkOff) break;
      hal_->delayUs(5);
    }
  }

  bool enableGccCbcr(uint32_t reg)
  {
    const uint32_t v = hal_->rdGcc(reg);
    hal_->wrGcc(reg, v | kCbcrClkEn);
    for (unsigned i = 0; i < 200; ++i) {
      if ((hal_->rdGcc(reg) & kCbcrClkOff) == 0) return true;
      hal_->delayUs(5);
    }
    return false;
  }

  bool configureDispRcg(uint32_t rcgOff, uint32_t srcSel, uint32_t hidDiv, bool useMnd,
                        uint32_t regM = 0, uint32_t regN = 0, uint32_t regD = 0)
  {
    uint32_t cfg = ((srcSel & 0x7u) << kRcgCfgSrcShift) | (hidDiv & 0x1fu);
    if (useMnd) {
      cfg |= kRcgCfgModeDualEdge;
      hal_->wrDispCc(rcgOff + kRcgM, regM);
      hal_->wrDispCc(rcgOff + kRcgN, regN);
      hal_->wrDispCc(rcgOff + kRcgD, regD);
    }
    hal_->wrDispCc(rcgOff + kRcgCfg, cfg);
    const uint32_t cmd = hal_->rdDispCc(rcgOff + kRcgCmd);
    hal_->wrDispCc(rcgOff + kRcgCmd, cmd | kRcgCmdUpdate);
    for (unsigned i = 0; i < 200; ++i) {
      if ((hal_->rdDispCc(rcgOff + kRcgCmd) & kRcgCmdUpdate) == 0) return true;
      hal_->delayUs(5);
    }
    return false;
  }

  // Park a DISPCC RCG back onto BI_TCXO (src=0, bypass) BEFORE disabling its child CBCRs
  // (matches Linux clk_rcg2_shared_disable / stock dp_power_park_clocks). If ROOT_OFF is already set,
  // temporarily assert ROOT_EN during CMD_UPDATE so the glitch-free mux handshake always completes.
  bool parkDispRcgToTcxo(uint32_t rcgOff)
  {
    const uint32_t cmdBefore = hal_->rdDispCc(rcgOff + kRcgCmd);
    const bool needForceRoot = (cmdBefore & kRcgRootOff) != 0u && (cmdBefore & kRcgCmdRootEn) == 0u;
    if (needForceRoot) {
      hal_->wrDispCc(rcgOff + kRcgCmd, cmdBefore | kRcgCmdRootEn);
      for (unsigned i = 0; i < 100u; ++i) {
        if ((hal_->rdDispCc(rcgOff + kRcgCmd) & kRcgRootOff) == 0u) break;
        hal_->delayUs(5);
      }
    }
    hal_->wrDispCc(rcgOff + kRcgCfg, 0u);
    const uint32_t cmd = hal_->rdDispCc(rcgOff + kRcgCmd);
    hal_->wrDispCc(rcgOff + kRcgCmd, cmd | kRcgCmdUpdate);
    bool ok = false;
    for (unsigned i = 0; i < 200u; ++i) {
      if ((hal_->rdDispCc(rcgOff + kRcgCmd) & kRcgCmdUpdate) == 0u) {
        ok = true;
        break;
      }
      hal_->delayUs(5);
    }
    if (needForceRoot) {
      const uint32_t cur = hal_->rdDispCc(rcgOff + kRcgCmd);
      hal_->wrDispCc(rcgOff + kRcgCmd, cur & ~kRcgCmdRootEn);
    }
    return ok;
  }

  void parkQmpDpTxLanes()
  {
    hal_->wrQmp(kQmpDpTxA + kTxHighzDrvrEn, 0x00u);
    hal_->wrQmp(kQmpDpTxA + kTxTransceiverBiasEn, 0x00u);
    hal_->wrQmp(kQmpDpTxA + kTxPolInv, 0x00u);
    hal_->wrQmp(kQmpDpTxB + kTxHighzDrvrEn, 0x00u);
    hal_->wrQmp(kQmpDpTxB + kTxTransceiverBiasEn, 0x00u);
    hal_->wrQmp(kQmpDpTxB + kTxPolInv, 0x00u);
  }

  void pulseDpControllerSwReset()
  {
    const uint32_t swReset = hal_->rdDpAhb(kAhbSwReset);
    hal_->wrDpAhb(kAhbSwReset, swReset | kAhbSwResetBit);
    hal_->delayUs(1000);
    hal_->wrDpAhb(kAhbSwReset, swReset & ~kAhbSwResetBit);
  }

  void capturePhyDump(uint32_t rateKhz, unsigned lanes, bool tps1Ready)
  {
    if (!hal_) return;
    const ClockGates g = readClockGates();
    phyDump_.valid = true;
    phyDump_.orientation = port_.orientation;
    phyDump_.pin = port_.pin;
    phyDump_.lanes = uint8_t(lanes);
    phyDump_.rateKhz = rateKhz;
    phyDump_.tps1Ready = tps1Ready;
    phyDump_.tcsrUsb3Ref = g.tcsrUsb3Clkref;
    if (g.canAccessQmp()) {
      phyDump_.comMode = hal_->rdQmp(kDpComPhyMode);
      phyDump_.comSwReset = hal_->rdQmp(kDpComSwReset);
      phyDump_.comPd = hal_->rdQmp(kDpComPowerDown);
      phyDump_.comSwi = hal_->rdQmp(kDpComSwi);
      phyDump_.comTypec = hal_->rdQmp(kDpComTypec);
      phyDump_.comOvrd = hal_->rdQmp(kDpComResetOvrd);

      phyDump_.phyCfg = hal_->rdQmp(kQmpDpPhy + kDpPhyCfg);
      phyDump_.phyCfg1 = hal_->rdQmp(kQmpDpPhy + kDpPhyCfg1);
      phyDump_.phyPd = hal_->rdQmp(kQmpDpPhy + kDpPhyPdCtl);
      phyDump_.phyMode = hal_->rdQmp(kQmpDpPhy + kDpPhyMode);
      phyDump_.phyVcoDiv = hal_->rdQmp(kQmpDpPhy + kDpPhyVcoDiv);
      phyDump_.phySt = hal_->rdQmp(kQmpDpPhy + kDpPhyStatus);
      phyDump_.phySpare0 = hal_->rdQmp(kQmpDpPhy + kDpPhySpare0);

      phyDump_.sdCmn = hal_->rdQmp(kQmpDpSerdes + kSerdesCmnStatus);
      phyDump_.sdCReady = hal_->rdQmp(kQmpDpSerdes + kSerdesCReadyStatus);
      phyDump_.sdResetSm = hal_->rdQmp(kQmpDpSerdes + kSerdesResetSmCntrl);
      phyDump_.sdBiasEn = hal_->rdQmp(kQmpDpSerdes + kSerdesBiasEnClkbuflrEn);

      phyDump_.txADrv = hal_->rdQmp(kQmpDpTxA + kTxDrvLvl);
      phyDump_.txAEmp = hal_->rdQmp(kQmpDpTxA + kTxEmpPost1Lvl);
      phyDump_.txABias = hal_->rdQmp(kQmpDpTxA + kTxTransceiverBiasEn);
      phyDump_.txAHz = hal_->rdQmp(kQmpDpTxA + kTxHighzDrvrEn);
      phyDump_.txAPol = hal_->rdQmp(kQmpDpTxA + kTxPolInv);

      phyDump_.txBDrv = hal_->rdQmp(kQmpDpTxB + kTxDrvLvl);
      phyDump_.txBEmp = hal_->rdQmp(kQmpDpTxB + kTxEmpPost1Lvl);
      phyDump_.txBBias = hal_->rdQmp(kQmpDpTxB + kTxTransceiverBiasEn);
      phyDump_.txBHz = hal_->rdQmp(kQmpDpTxB + kTxHighzDrvrEn);
      phyDump_.txBPol = hal_->rdQmp(kQmpDpTxB + kTxPolInv);
    }
    if (g.mdssGdscOn()) {
      phyDump_.ccLinkRcgCmd = hal_->rdDispCc(kCcDpLinkRcg + kRcgCmd);
      phyDump_.ccLinkRcgCfg = hal_->rdDispCc(kCcDpLinkRcg + kRcgCfg);
      phyDump_.ccLinkDiv = hal_->rdDispCc(kCcDpLinkDiv);
      phyDump_.ccLinkCbcr = hal_->rdDispCc(kCcDpLink);
      phyDump_.ccLinkIntfCbcr = hal_->rdDispCc(kCcDpLinkIntf);
      phyDump_.ccPxlRcgCmd = hal_->rdDispCc(kCcDpPixel0Rcg + kRcgCmd);
      phyDump_.ccPxlRcgCfg = hal_->rdDispCc(kCcDpPixel0Rcg + kRcgCfg);
    }
    if (g.canAccessDpCore()) {
      phyDump_.dpAhbPhyCtrl = hal_->rdDpAhb(kAhbPhyCtrl);
      phyDump_.dpAhbClkCtrl = hal_->rdDpAhb(kAhbClkCtrl);
      phyDump_.dpAhbClkActive = hal_->rdDpAhb(kAhbClkActive);
    }
    if (g.canAccessDpLink()) {
      phyDump_.dpMlCtrl = hal_->rdDpLink(kLinkMainlinkCtrl);
      phyDump_.dpStateCtrl = hal_->rdDpLink(kLinkStateCtrl);
      phyDump_.dpCfgCtrl = hal_->rdDpLink(kLinkConfigCtrl);
      phyDump_.dpLaneMap = hal_->rdDpLink(kLinkLaneMap);
      phyDump_.dpMlReady = hal_->rdDpLink(kLinkMainlinkReady);
    } else {
      phyDump_.dpMlCtrl = 0u;
      phyDump_.dpStateCtrl = 0u;
      phyDump_.dpCfgCtrl = 0u;
      phyDump_.dpLaneMap = 0u;
      phyDump_.dpMlReady = 0u;
    }
  }
  void clearAuxPhyInterrupts()
  {
    (void)hal_->rdDpAux(kAuxPhyIntStatus);
    hal_->wrDpAux(kAuxPhyIntClear, 0x1fu);
    hal_->wrDpAux(kAuxPhyIntClear, 0x9fu);
    hal_->wrDpAux(kAuxPhyIntClear, 0x00u);
  }

  void resetDpAuxController()
  {
    if (!readClockGates().canAccessDpCore()) return;
    uint32_t ctrl = hal_->rdDpAux(kAuxCtrl);
    hal_->wrDpAux(kAuxCtrl, ctrl | kAuxCtrlReset);
    hal_->delayUs(1000);
    hal_->wrDpAux(kAuxCtrl, ctrl & ~kAuxCtrlReset);
  }

  // DP 1.4 / stock msm_drm.ko dp_link_power_up(): wake sink/bridge from D3/D3_AUX_ON into D0 (DPCD 0x00600 = 0x01).
  void wakeSinkD0()
  {
    if (!hal_ || sinkD0Woken_ || caps_.revision < 0x11u) return;
    sinkD0Woken_ = true;
    const bool firstD0 = !trainDiag_.d0Attempted;
    trainDiag_.d0Attempted = true;

    uint8_t val = 0;
    DpAuxStatus st = DpAuxStatus::Timeout;
    for (unsigned i = 0; i < 3u; ++i) {
      st = dpAuxTransfer(true, true, 0x00600u, &val, 1u);
      if (st == DpAuxStatus::Ack) break;
      if (st != DpAuxStatus::Defer && st != DpAuxStatus::Timeout) break;
      hal_->delayUs(1000);
    }
    if (st != DpAuxStatus::Ack) {
      trainDiag_.d0Ok = false;
      return;
    }
    if (firstD0) trainDiag_.d0Before = val;
    uint8_t next = static_cast<uint8_t>((val & ~0x07u) | 0x01u); // DP_SET_POWER_MASK (0x7) -> DP_SET_POWER_D0 (0x1)
    for (unsigned i = 0; i < 3u; ++i) {
      st = dpAuxTransfer(true, false, 0x00600u, &next, 1u);
      if (st == DpAuxStatus::Ack) break;
      if (st != DpAuxStatus::Defer && st != DpAuxStatus::Timeout) break;
      hal_->delayUs(1000);
    }
    trainDiag_.d0After = next;
    trainDiag_.d0Ok = (st == DpAuxStatus::Ack);
    if (trainDiag_.d0Ok) {
      hal_->delayUs(2000);
    }
  }

  void initQmpDpAuxPhy()
  {
    qmpDpPowered_ = true;
    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x00u);
    hal_->wrQmp(kQmpDpSerdes + kSerdesResetSmCntrl, 0x00u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyPdCtl, kPdPwrdn | kPdPsr | kPdAux | kPdPll | kPdClamp);
    hal_->wrQmp(kQmpDpSerdes + kSerdesBiasEnClkbuflrEn, 0x17u);
    for (const auto &w : sm8750_dp_qmp_aux_dp_phy) {
      hal_->wrQmp(kQmpDpPhy + w.offset, w.value);
    }
    hal_->wrQmp(kQmpDpPhy + kDpPhyAuxIntMask, kDpPhyAuxIntErrMask);
  }

  void pulseDpControllerPhyReset()
  {
    // Stock msm_drm.ko dp_catalog_ctrl_phy_reset(): requires DP_COM_RESET_OVRD_CTRL[1:0] == 0 so
    // DP0's DP_PHY_CTRL (+0x14) hardware reset reaches QMP DP PHY & PLL without disturbing USB3 PHY.
    hal_->wrDpAhb(kAhbPhyCtrl, kAhbPhyReset | kAhbPhyResetPll);
    hal_->delayUs(1000);
    hal_->wrDpAhb(kAhbPhyCtrl, 0u);
    hal_->delayUs(1000);
  }

  // Enable clocks, switch FSA4480 SBU (USB2 kept ON), initialize QMP v8 AUX + DP AUX controller.
  EngineStatus prepareAuxHardware(const PinInfo &pin)
  {
    if (!hal_) return EngineStatus::Unclocked;
    // 1. Switch FSA4480 SBU lines (keeping USB 2.0 DN/DP enabled in all pin assignments C/D/E/F).
    const Fsa4480Plan plan = fsa4480Plan(true, port_.pin, port_.orientation);
    if (!plan.valid) return EngineStatus::UnsupportedPin;
    if (!fsa4480Apply(*hal_, plan, fsa_)) return EngineStatus::Fsa4480Error;
    fsaSwitchedToDp_ = true;

    // 2. Verify MDSS GDSC and USB3 PHY GDSC are powered (never force-toggle GDSC while panel/USB are live).
    ClockGates g = readClockGates();
    if (!g.mdssGdscOn() || !g.usb3PhyGdscOn()) return EngineStatus::Unclocked;

    // Ensure USB3 clkref + QMP AUX clocks are active.
    if (!g.usb3ClkrefOn()) hal_->wrTcsr(kTcsrUsb3ClkrefEn, g.tcsrUsb3Clkref | 1u);
    if (!g.usb3PhyAuxOn() && !enableGccCbcr(kGccUsb3PhyAux)) return EngineStatus::ClockError;
    if (!g.usb3PhyComAuxOn() && !enableGccCbcr(kGccUsb3PhyComAux)) return EngineStatus::ClockError;

    // Ensure DISPCC AHB + DPTX0 AUX clock (19.2 MHz TCXO) are active before touching DP0 controller.
    if (!g.mdssAhbOn() && !enableDispCbcr(kCcAhb)) return EngineStatus::ClockError;
    if (!configureDispRcg(kCcDpAuxRcg, kRcgSrcTcxo, 0u, false)) return EngineStatus::ClockError;
    if (!g.dpAuxOn()) {
      if (!enableDispCbcr(kCcDpAux)) return EngineStatus::ClockError;
      enabledAuxClk_ = true;
    }

    g = readClockGates();
    if (!g.canAccessQmp() || !g.canAccessDpCore()) return EngineStatus::Unclocked;

    if (!inTrainRetry_) {
      ++phyDump_.plugCount;
      phyDumpCapturedThisPlug_ = false;
      phyDump_.preValid = true;
      phyDump_.preComMode = hal_->rdQmp(kDpComPhyMode);
      phyDump_.preComPd = hal_->rdQmp(kDpComPowerDown);
      phyDump_.preComOvrd = hal_->rdQmp(kDpComResetOvrd);
      phyDump_.prePhyPd = hal_->rdQmp(kQmpDpPhy + kDpPhyPdCtl);
      phyDump_.preTxABias = hal_->rdQmp(kQmpDpTxA + kTxTransceiverBiasEn);
      phyDump_.preTxBBias = hal_->rdQmp(kQmpDpTxB + kTxTransceiverBiasEn);
    }

    // 3. Configure QMP Combo PHY v8 DP_COM in exact stock SM8850 dp_catalog_ctrl_usb_reset() order
    //    (preserving USB3 reset bits [3:2] in RESET_OVRD_CTRL):
    //    OVRD_MUX=1 -> PHY_MODE -> SW_RESET=1 -> TYPEC_CTRL -> SWI_CTRL -> SW_RESET=0 -> POWER_DOWN=1 -> OVRD[1:0]=0.
    const bool reverse = (port_.orientation == 1);
    const uint32_t ovrd = hal_->rdQmp(kDpComResetOvrd);
    hal_->wrQmp(kDpComResetOvrd, (ovrd & ~(kOvrdDpReset | kOvrdDpResetMux)) | kOvrdDpResetMux);
    hal_->wrQmp(kDpComPhyMode, pin.qmpMode);
    hal_->wrQmp(kDpComSwReset, 1u);
    hal_->delayUs(10);
    const uint32_t typec = kTypecPortSelectMux | (reverse ? kTypecPortSelectVal : 0u);
    hal_->wrQmp(kDpComTypec, typec);
    const uint32_t swi = hal_->rdQmp(kDpComSwi);
    hal_->wrQmp(kDpComSwi, swi & ~0x3u);
    hal_->wrQmp(kDpComSwReset, 0u);
    const uint32_t pd = hal_->rdQmp(kDpComPowerDown);
    hal_->wrQmp(kDpComPowerDown, pd | kDpComSwPwrdn);
    // Clear both DP reset & DP reset override mux (bits [1:0]) so DP0 DP_PHY_CTRL (+0x14) reaches QMP DP PHY!
    hal_->wrQmp(kDpComResetOvrd, ovrd & ~(kOvrdDpReset | kOvrdDpResetMux));

    // 4. Reset DP0 controller and pulse DP_PHY_CTRL cold-reset BEFORE QMP AUX init so replug starts identical to boot.
    pulseDpControllerSwReset();
    dpHwVersion_ = hal_->rdDpAhb(kAhbHwVersion);
    pulseDpControllerPhyReset();

    // 5. QMP v4/v8 DP AUX init (kaanapali_usb3dpphy_cfg uses qmp_v4_dp_aux_init).
    initQmpDpAuxPhy();

    // 6. Reset & enable DP AUX channel.
    resetDpAuxController();
    hal_->wrDpAux(kAuxTimeoutCount, 0xffffu);
    hal_->wrDpAux(kAuxLimits, 0xffffu);
    const uint32_t auxCtrl = hal_->rdDpAux(kAuxCtrl);
    hal_->wrDpAux(kAuxCtrl, auxCtrl | kAuxCtrlEnable);
    hal_->wrDpAhb(kAhbIntrStatus, kIntrStatus1Events << kIntrStatus1AckShift);
    hal_->wrDpAhb(kAhbIntrStatus2, (kIntr2ReadyForVideo | kIntr2IdlePatternSent) << kIntrStatus1AckShift);

    auxReady_ = true;
    sinkD0Woken_ = false;
    return EngineStatus::AuxEdidReady;
  }

  // Level 2: bring up AUX, probe DPCD 0x0000 (+0x2200), read & parse EDID, compute fitting modes.
  EngineStatus bringupAuxAndEdid(const PinInfo &pin)
  {
    const EngineStatus st = prepareAuxHardware(pin);
    if (st != EngineStatus::AuxEdidReady) {
      teardownHardware(true);
      status_ = st;
      return status_;
    }

    EngineSink sink(*this);
    DpReceiverCaps selected{};
    DpAuxStatus reply{};
    if (!dp_train_detail::readReceiverCaps(sink, selected, reply)) {
      teardownHardware(true);
      status_ = EngineStatus::AuxError;
      return status_;
    }
    sink.selectReceiverCaps(selected);

    // Read base EDID block (128 bytes) + advertised extension blocks (up to kEdidMaxBlocks).
    memset(edidRaw_, 0, sizeof(edidRaw_));
    edidBytes_ = 0;
    size_t totalBlocks = 1;
    for (size_t block = 0; block < totalBlocks; ++block) {
      for (size_t off = 0; off < kEdidBlockBytes; off += kDpEdidAuxChunk) {
        DpAuxStatus auxSt = DpAuxStatus::Timeout;
        for (unsigned attempt = 0; attempt < kDpEdidAuxAttempts; ++attempt) {
          auxSt = readEdidChunk(block * kEdidBlockBytes + off, edidRaw_ + block * kEdidBlockBytes + off,
                                kDpEdidAuxChunk);
          if (auxSt == DpAuxStatus::Ack) break;
          if (auxSt != DpAuxStatus::Defer && auxSt != DpAuxStatus::Timeout) break;
          hal_->delayUs(kDpEdidAuxRetryDelayUs);
        }
        if (auxSt != DpAuxStatus::Ack) {
          teardownHardware(true);
          status_ = EngineStatus::AuxError;
          return status_;
        }
      }
      edidBytes_ = uint32_t((block + 1) * kEdidBlockBytes);
      if (block == 0) {
        const size_t extCount = edidRaw_[126];
        if (extCount >= kEdidMaxBlocks) {
          teardownHardware(true);
          status_ = EngineStatus::EdidError;
          return status_;
        }
        totalBlocks = 1 + extCount;
      }
    }

    lastEdidStatus_ = parseEdid(edidRaw_, edidBytes_, edid_);
    if (lastEdidStatus_ != EdidStatus::Ok) {
      teardownHardware(true);
      status_ = EngineStatus::EdidError;
      return status_;
    }
    const DpLink capLink{caps_.maxRateKhz < kSm8750DpMaxRateKhz ? caps_.maxRateKhz : kSm8750DpMaxRateKhz,
                         pin.lanes < caps_.maxLanes ? pin.lanes : caps_.maxLanes};
    modes_ = buildDpExternalModes(edid_, capLink, DpPixelFormat::Rgb8);
    status_ = EngineStatus::AuxEdidReady;
    return status_;
  }

  // QMP Combo PHY v8 DP PLL/TX init & live swing/pre-emphasis programming (kaanapali_usb3dpphy_cfg).
  bool configurePhyAndLinkClocks(uint32_t rateKhz, unsigned lanes, DpDrive drive)
  {
    DpQmpPhySettings settings{};
    if (!hal_ || !lookupDpQmpPhy(rateKhz, drive, settings) || !settings.rate) {
      lastPhyStage_ = 1;
      return false;
    }
    if (!readClockGates().canAccessQmp()) {
      lastPhyStage_ = 1;
      return false;
    }

    const uint32_t drvReg = uint32_t(settings.swing | kBaldurDpQmpTxDrvMuxEn);
    const uint32_t empReg = uint32_t(settings.preemphasis | kBaldurDpQmpTxEmpMuxEn);

    // Fast path during active link training: update swing/pre-emphasis without resetting the PLL.
    if (linkPowered_ && trainedPhyRateKhz_ == rateKhz && trainedPhyLanes_ == lanes) {
      hal_->wrQmp(kQmpDpTxA + kTxDrvLvl, drvReg);
      hal_->wrQmp(kQmpDpTxA + kTxEmpPost1Lvl, empReg);
      hal_->wrQmp(kQmpDpTxB + kTxDrvLvl, drvReg);
      hal_->wrQmp(kQmpDpTxB + kTxEmpPost1Lvl, empReg);
      return true;
    }

    // Re-configuring rate or lane count during link-training fallback: cleanly stop mainlink,
    // park DISPCC LINK RCG onto TCXO BEFORE disabling CBCRs, park TX/PHY/SerDes, power-cycle &
    // cold-reset QMP DP PHY (20 ms settle), and restore AUX PD bits BEFORE reprogramming SerDes PLL.
    if (linkPowered_ || enabledLinkClks_) {
      const ClockGates g = readClockGates();
      if (g.canAccessDpLink()) {
        hal_->wrDpLink(kLinkStateCtrl, 0u);
        const uint32_t ml = hal_->rdDpLink(kLinkMainlinkCtrl);
        hal_->wrDpLink(kLinkMainlinkCtrl, ml & ~kMainlinkEnable);
      }
      if (g.mdssGdscOn() && (enabledLinkClks_ || g.dpLinkOn() || g.dpLinkIntfOn())) {
        phyDump_.linkRcgParkOk = parkDispRcgToTcxo(kCcDpLinkRcg);
        disableDispCbcr(kCcDpLinkIntf);
        disableDispCbcr(kCcDpLink);
        enabledLinkClks_ = false;
      }
      parkQmpDpTxLanes();
      hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x00u);
      hal_->wrQmp(kQmpDpSerdes + kSerdesResetSmCntrl, 0x00u);
      hal_->wrQmp(kQmpDpPhy + kDpPhyPdCtl, kPdPoweredOff);
      hal_->delayUs(20000);
      if (g.canAccessDpCore()) {
        pulseDpControllerPhyReset();
      }
      initQmpDpAuxPhy();
      linkPowered_ = false;
      trainedPhyRateKhz_ = 0;
      trainedPhyLanes_ = 0;
    }

    // Ensure TX lane drivers, PHY SM, and SerDes reset SM are parked identical to cold boot before SerDes tables.
    const bool reverse = (port_.orientation == 1);
    parkQmpDpTxLanes();
    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x00u);
    hal_->wrQmp(kQmpDpSerdes + kSerdesResetSmCntrl, 0x00u);
    // Match stock SM8850 msm_drm.ko dp_catalog_ctrl_phy_lane_cfg_v420 (DP_PHY + 0xc8).
    hal_->wrQmp(kQmpDpPhy + kDpPhySpare0, (0x10u << (reverse ? 1u : 0u)) | (lanes & 0xfu));

    // Full QMP PHY v8 DP PLL bring-up with SM8850 qmp_v6_n4_dp_serdes_tbl (PLL_IVCO = 0x07).
    for (unsigned i = 0; i < kBaldurDpQmpSerdesCommonCount; ++i) {
      hal_->wrQmp(kQmpDpSerdes + kBaldurDpQmpSerdesCommon[i].offset, kBaldurDpQmpSerdesCommon[i].value);
    }
    for (unsigned i = 0; i < settings.rate->serdes_count; ++i) {
      hal_->wrQmp(kQmpDpSerdes + settings.rate->serdes[i].offset, settings.rate->serdes[i].value);
    }
    for (const auto &w : sm8750_dp_qmp_tx_shared) {
      hal_->wrQmp(kQmpDpTxA + w.offset, w.value);
      hal_->wrQmp(kQmpDpTxB + w.offset, w.value);
    }

    // Initial TX defaults then requested cursor values (qmp_v4_configure_dp_tx).
    hal_->wrQmp(kQmpDpTxA + kTxDrvLvl, 0x27u);
    hal_->wrQmp(kQmpDpTxB + kTxDrvLvl, 0x27u);
    hal_->wrQmp(kQmpDpTxA + kTxEmpPost1Lvl, 0x20u);
    hal_->wrQmp(kQmpDpTxB + kTxEmpPost1Lvl, 0x20u);
    hal_->wrQmp(kQmpDpTxA + kTxDrvLvl, drvReg);
    hal_->wrQmp(kQmpDpTxA + kTxEmpPost1Lvl, empReg);
    hal_->wrQmp(kQmpDpTxB + kTxDrvLvl, drvReg);
    hal_->wrQmp(kQmpDpTxB + kTxEmpPost1Lvl, empReg);

    // qmp_v456_configure_dp_phy
    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg1, 0x0fu);

    uint32_t pdCtl = kPdPwrdn | kPdAux | kPdPll | kPdClamp;
    if (lanes == 4 || reverse) pdCtl |= kPdLane01;
    if (lanes == 4 || !reverse) pdCtl |= kPdLane23;
    hal_->wrQmp(kQmpDpPhy + kDpPhyPdCtl, pdCtl);
    hal_->wrQmp(kQmpDpPhy + kDpPhyMode, reverse ? kDpPhyModeReverse : kDpPhyModeNormal);
    hal_->wrQmp(kQmpDpPhy + kDpPhyAuxCfg0 + 4u, 0x13u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyAuxCfg0 + 8u, 0xa4u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyTx0Tx1LaneCtl, 0x05u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyTx2Tx3LaneCtl, 0x05u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyVcoDiv, settings.rate->vco_div);

    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x01u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x05u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x01u);
    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x09u);
    hal_->wrQmp(kQmpDpSerdes + kSerdesResetSmCntrl, 0x20u);

    if (!pollQmpMask(kQmpDpSerdes + kSerdesCReadyStatus, kCReady)) {
      lastPhyStage_ = 2;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }
    if (!pollQmpMask(kQmpDpSerdes + kSerdesCmnStatus, kCmnFreqDone)) {
      lastPhyStage_ = 3;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }
    if (!pollQmpMask(kQmpDpSerdes + kSerdesCmnStatus, kCmnPllLocked)) {
      lastPhyStage_ = 4;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }

    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x19u);
    if (!pollQmpMask(kQmpDpPhy + kDpPhyStatus, kPhyTsyncDone)) {
      lastPhyStage_ = 5;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }
    if (!pollQmpMask(kQmpDpPhy + kDpPhyStatus, kPhyReady)) {
      lastPhyStage_ = 6;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }

    // qmp_v4_configure_dp_phy lane bias / high-Z / polarity
    uint32_t bias0 = 0x3fu, bias1 = 0x3fu, drvr0 = 0x10u, drvr1 = 0x10u;
    if (lanes == 1) {
      bias0 = reverse ? 0x3eu : 0x15u;
      bias1 = reverse ? 0x15u : 0x3eu;
      drvr0 = reverse ? 0x13u : 0x10u;
      drvr1 = reverse ? 0x10u : 0x13u;
    } else if (lanes == 2) {
      bias0 = reverse ? 0x3fu : 0x15u;
      bias1 = reverse ? 0x15u : 0x3fu;
    }
    hal_->wrQmp(kQmpDpTxA + kTxHighzDrvrEn, drvr0);
    hal_->wrQmp(kQmpDpTxA + kTxTransceiverBiasEn, bias0);
    hal_->wrQmp(kQmpDpTxB + kTxHighzDrvrEn, drvr1);
    hal_->wrQmp(kQmpDpTxB + kTxTransceiverBiasEn, bias1);

    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x18u);
    hal_->delayUs(2000);
    hal_->wrQmp(kQmpDpPhy + kDpPhyCfg, 0x19u);
    if (!pollQmpMask(kQmpDpPhy + kDpPhyStatus, kPhyReady)) {
      lastPhyStage_ = 7;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }

    hal_->wrQmp(kQmpDpTxA + kTxPolInv, 0x0au);
    hal_->wrQmp(kQmpDpTxB + kTxPolInv, 0x0au);
    hal_->wrQmp(kQmpDpTxA + kTxDrvLvl, drvReg);
    hal_->wrQmp(kQmpDpTxB + kTxDrvLvl, drvReg);
    hal_->wrQmp(kQmpDpTxA + kTxEmpPost1Lvl, empReg);
    hal_->wrQmp(kQmpDpTxB + kTxEmpPost1Lvl, empReg);

    // Enable DISPCC DPTX0 link clocks sourced from DP0_PHY_PLL_LINK_CLK (parent map 8: src 1).
    if (!configureDispRcg(kCcDpLinkRcg, kRcgSrcDp0Link, 0u, false)) {
      lastPhyStage_ = 8;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }
    if (!enableDispCbcr(kCcDpLink)) {
      lastPhyStage_ = 8;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }
    enabledLinkClks_ = true;
    if (!enableDispCbcr(kCcDpLinkIntf)) {
      lastPhyStage_ = 8;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }

    if (!readClockGates().canAccessDpLink()) {
      lastPhyStage_ = 8;
      capturePhyDump(rateKhz, lanes, false);
      return false;
    }
    lastPhyStage_ = 0;

    // Pulse DP_SW_RESET (DP_AHB + 0x10) WHILE DPTX0_LINK + DPTX0_LINK_INTF clocks are running
    // (matches stock SM8850 msm_drm.ko dp_ctrl_setup_main_link -> dp_catalog_ctrl_reset) so
    // synchronous link-domain datapath FSMs reset cleanly from prior Plug #1 stream/PUSH_IDLE state.
    pulseDpControllerSwReset();
    if ((hal_->rdDpAux(kAuxCtrl) & kAuxCtrlEnable) == 0u) {
      hal_->wrDpAux(kAuxTimeoutCount, 0xffffu);
      hal_->wrDpAux(kAuxLimits, 0xffffu);
      hal_->wrDpAux(kAuxCtrl, hal_->rdDpAux(kAuxCtrl) | kAuxCtrlEnable);
    }

    // Clear stale stream registers before programming mainlink, lane mapping & safe-to-exit level.
    hal_->wrDpLink(kLinkStateCtrl, 0u);
    hal_->wrDpLink(kLinkMisc, 0u);
    hal_->wrDpLink(kLinkMvid, 0u);
    hal_->wrDpLink(kLinkNvid, 0u);
    hal_->wrDpLink(kLinkTotalHorVer, 0u);
    hal_->wrDpLink(kLinkActiveHorVer, 0u);
    hal_->wrDpLink(kLinkValidBoundary, 0u);
    hal_->wrDpLink(kLinkTu, 0u);
    hal_->wrDpLink(kLinkValidBoundary2, 0u);

    hal_->wrDpLink(kLinkLaneMap, 0xe4u); // identity map: 0->0, 1->1, 2->2, 3->3
    uint32_t cfg = (2u << kCfgLsclkDivShift) | ((lanes - 1u) << kCfgLanesShift) |
                   kCfgProgressive | kCfgStaticDynCn | kCfgSyncAsync;
    if (caps_.enhancedFraming) cfg |= kCfgEnhancedFraming;
    if (caps_.edpAlternateScrambler) cfg |= kCfgAssr;
    hal_->wrDpLink(kLinkConfigCtrl, cfg);
    const uint32_t safeToExitLevel = (lanes == 4u) ? 5u : (lanes == 2u) ? 8u : 14u;
    const uint32_t curLevels = hal_->rdDpLink(kLinkLevels);
    hal_->wrDpLink(kLinkLevels, (curLevels & 0xfe0u) | safeToExitLevel);

    // Stock SM8850 msm_drm.ko dp_catalog_ctrl_config_ctrl -> dp_catalog_ctrl_mainlink_ctrl:
    // assert FB_BOUNDARY_SEL (BIT 25) before pulsing MAINLINK_RESET (BIT 1) and MAINLINK_ENABLE (BIT 0).
    uint32_t ml = (hal_->rdDpLink(kLinkMainlinkCtrl) & ~(kMainlinkReset | kMainlinkEnable | kMainlinkFlushSdePeriph)) |
                  kMainlinkFbBoundarySel;
    hal_->wrDpLink(kLinkMainlinkCtrl, ml);
    hal_->wrDpLink(kLinkMainlinkCtrl, ml | kMainlinkReset);
    hal_->wrDpLink(kLinkMainlinkCtrl, ml);
    hal_->wrDpLink(kLinkMainlinkCtrl, ml | kMainlinkEnable);

    trainedPhyRateKhz_ = rateKhz;
    trainedPhyLanes_ = lanes;
    linkPowered_ = true;
    if (!phyDumpCapturedThisPlug_) {
      capturePhyDump(rateKhz, lanes, false);
    }
    return true;
  }

  bool pollQmpMask(uint32_t offset, uint32_t mask)
  {
    for (unsigned i = 0; i < 20; ++i) {
      if (hal_->rdQmp(offset) & mask) return true;
      hal_->delayUs(500);
    }
    return false;
  }

  void setTrainingPattern(DpTrainingPattern pattern)
  {
    if (!readClockGates().canAccessDpLink()) return;
    uint32_t bit = 0;
    switch (pattern) {
      case DpTrainingPattern::Disabled: bit = 0; break;
      case DpTrainingPattern::Tps1: bit = kStateTps1; break;
      case DpTrainingPattern::Tps2: bit = kStateTps2; break;
      case DpTrainingPattern::Tps3: bit = kStateTps3; break;
      case DpTrainingPattern::Tps4: bit = kStateTps4; break;
    }
    hal_->wrDpLink(kLinkStateCtrl, bit);
    bool ready = (bit == 0u);
    if (bit) {
      const uint32_t readyBit = bit << kMainlinkReadyTrainShift;
      for (unsigned i = 0; i < 200; ++i) {
        if (hal_->rdDpLink(kLinkMainlinkReady) & readyBit) {
          ready = true;
          break;
        }
        hal_->delayUs(50);
      }
    }
    if (pattern == DpTrainingPattern::Tps1) {
      if (ready) trainDiag_.tps1Ready = true;
      if (!phyDumpCapturedThisPlug_) {
        capturePhyDump(trainedPhyRateKhz_, trainedPhyLanes_, ready);
        phyDumpCapturedThisPlug_ = true;
      }
    }
  }

  // Configure DISPCC PIXEL0 MND, DP mainlink MSA/TU, and launch TPG (Level 3) or DPU 13.0 INTF0 (Level 4).
  bool startVideoStream(DpLink link, const DpExternalTiming &mode, DpPixelFormat format)
  {
    DpStreamParameters stream{};
    const bool useTpg = this->useTpg();
    if (!computeDpStream(mode, link, format, useTpg, liveMdpClock(), stream)) {
      lastStreamStage_ = 1;
      return false;
    }
    const auto &msa = stream.msa;
    const auto &mnd = stream.mnd;
    const auto &tu = stream.tu;
    const bool wideBus = stream.wideBus;
    if (!useTpg && !prepareScanout(mode, format, stream.dualLm)) {
      lastStreamStage_ = 2;
      return false;
    }

    // Enable DISPCC DPTX0 PIXEL0 clock sourced from DP0_PHY_PLL_VCO_DIV_CLK (parent map 5: src 2).
    const bool useMnd = mnd.m < mnd.n;
    if (!configureDispRcg(kCcDpPixel0Rcg, kRcgSrcDp0VcoDiv, 0u, useMnd, mnd.regM, mnd.regN, mnd.regD)) {
      lastStreamStage_ = 3;
      return false;
    }
    if (!enableDispCbcr(kCcDpPixel0)) { lastStreamStage_ = 3; return false; }
    enabledPixel0Clk_ = true;

    if (!readClockGates().canAccessDpP0()) { lastStreamStage_ = 3; return false; }

    // CFG[9:8] is independent of ASSR (bit 10). MSA uses the same format.
    uint32_t cfg = hal_->rdDpLink(kLinkConfigCtrl);
    cfg &= ~(0x3u << kCfgBpcShift);
    cfg |= uint32_t(dpPixelFormatInfo(format).cfgBpc) << kCfgBpcShift;
    hal_->wrDpLink(kLinkConfigCtrl, cfg);

    const uint32_t misc = uint32_t(msa.misc0) | kMisc0SyncClk | (uint32_t(msa.misc1) << 8);
    hal_->wrDpLink(kLinkMisc, misc);

    // Program DP Link timing registers (msa.hStart = hSync + hBackPorch, msa.vStart = vSync + vBackPorch).
    hal_->wrDpLink(kLinkTotalHorVer, (uint32_t(msa.vTotal) << 16) | msa.hTotal);
    hal_->wrDpLink(kLinkStartHorVer, (uint32_t(msa.vStart) << 16) | msa.hStart);
    const uint32_t polWidth =
        (uint32_t(msa.vSyncWidth) << 16) | (msa.vSyncPositive ? 0u : (1u << 31)) |
        uint32_t(msa.hSyncWidth) | (msa.hSyncPositive ? 0u : (1u << 15));
    hal_->wrDpLink(kLinkHsyncVsyncWidthPol, polWidth);
    hal_->wrDpLink(kLinkActiveHorVer, (uint32_t(msa.vActive) << 16) | msa.hActive);

    uint32_t intfCfg = hal_->rdDpP0(kP0IntfConfig);
    if (wideBus) intfCfg |= kP0IntfWideBus;
    else intfCfg &= ~kP0IntfWideBus;
    hal_->wrDpP0(kP0IntfConfig, intfCfg);
    // Explicitly configure SST async FIFO (patch 0175), ensure DP P0 TPG/BIST bit 0 is off, and set
    // DP_P0 TIMING_ENGINE_EN BIT(8) (0x100) matching stock SM8850 msm_drm.ko dp_catalog_panel_config_ctrl.
    hal_->wrDpP0(kP0AsyncFifoConfig, 0u);
    if (!useTpg) {
      hal_->wrDpP0(kP0TpgMain, 0u);
      hal_->wrDpP0(kP0BistEnable, 0u);
      const uint32_t te = hal_->rdDpP0(kP0TimingEngineEn);
      hal_->wrDpP0(kP0TimingEngineEn, (te & ~1u) | kP0TimingEngineDpuEn);
    }

    hal_->wrDpLink(kLinkMvid, mnd.mvid);
    hal_->wrDpLink(kLinkNvid, mnd.nvid);
    hal_->wrDpP0(kP0DscDto, 0u);

    // Program exact Qualcomm Transfer Unit parameters (delay_start_link + boundary moderation).
    const uint32_t validBoundary = tu.regValidBoundary();
    const uint32_t dpTu = tu.regTu();
    const uint32_t validBoundary2 = tu.regValidBoundary2();
    hal_->wrDpLink(kLinkValidBoundary, validBoundary);
    hal_->wrDpLink(kLinkTu, dpTu);
    hal_->wrDpLink(kLinkValidBoundary2, validBoundary2);

    if (useTpg) {
      if (!sendVideo()) { lastStreamStage_ = 5; return false; }
      programDpP0Tpg(mode);
      tpgActive_ = true;
      wideBusActive_ = false;
      lastStreamStage_ = 0;
      ++streamStartCount_;
      status_ = EngineStatus::StreamingTpg;
      return captureActiveSnapshot(link, mode, dpTu, validBoundary, validBoundary2, true);
    }

    // Enable DPU 13.0 INTF0 video timing engine FIRST, then assert DP SEND_VIDEO and poll READY_FOR_VIDEO.
    if (!enableDpu13Scanout(mode, wideBus, stream.dualLm)) {
      hal_->wrDpLink(kLinkStateCtrl, 0u);
      lastStreamStage_ = 4;
      return false;
    }

    if (!sendVideo()) {
      lastStreamStage_ = 5;
      return false;
    }
    wideBusActive_ = wideBus;
    if (!captureActiveSnapshot(link, mode, dpTu, validBoundary, validBoundary2, false)) {
      lastStreamStage_ = 6;
      return false;
    }
    lastStreamStage_ = 0;
    ++streamStartCount_;
    status_ = EngineStatus::StreamingDpu;
    if (!busy()) startSoundIfReady();
    return true;
  }

  // DP_INTR_STATUS2 is latched. A previous stream's READY or IDLE
  // indication must not satisfy a later SEND_VIDEO or PUSH_IDLE.
  bool linkTransition(uint32_t command, uint32_t event, unsigned polls, unsigned us)
  {
    if (!hal_->displayAccessible() || !readClockGates().canAccessDpLink()) return false;
    hal_->wrDpAhb(kAhbIntrStatus2, event << 1);
    if (hal_->rdDpAhb(kAhbIntrStatus2) & event) return false;
    hal_->wrDpLink(kLinkStateCtrl, command);
    for (unsigned i = 0; i < polls; ++i) {
      if (!hal_->displayAccessible() || !readClockGates().canAccessDpLink()) return false;
      if ((hal_->rdDpAhb(kAhbIntrStatus2) & event) &&
          (command != kStateSendVideo || (hal_->rdDpLink(kLinkMainlinkReady) & kMainlinkReadyForVideo))) {
        hal_->wrDpAhb(kAhbIntrStatus2, event << 1);
        return true;
      }
      hal_->delayUs(us);
    }
    return false;
  }

  bool sendVideo() { return linkTransition(kStateSendVideo, kIntr2ReadyForVideo, 50, 1000); }
  bool pushIdle() { return linkTransition(kStatePushIdle, kIntr2IdlePatternSent, 100, 100); }

  // Retain the mapping from Prepare through CPU writes, Apply, and rollback.
  // Drain CTL and INTF before parking PIXEL0 or changing the source layout.
  bool stopStreamKeepLink()
  {
    sound_.stop(*hal_, readClockGates().canAccessDpLink(), false);
    if (quarantined_ || !disableDpu13Scanout() || !linkPowered_ || !pushIdle()) return quarantine();
    hal_->wrDpLink(kLinkStateCtrl, 0u);
    if (!releaseExperimentalXins()) return quarantine();
    if (enabledPixel0Clk_) {
      if (!readClockGates().canAccessDpP0()) return quarantine();
      const uint32_t te = hal_->rdDpP0(kP0TimingEngineEn);
      hal_->wrDpP0(kP0TimingEngineEn, te & ~1u);
      phyDump_.pixel0RcgParkOk = parkDispRcgToTcxo(kCcDpPixel0Rcg);
      if (!phyDump_.pixel0RcgParkOk) return quarantine();
      disableDispCbcr(kCcDpPixel0);
      enabledPixel0Clk_ = false;
    }
    return true;
  }

  bool releaseExperimentalXins()
  {
    if (!xinPending_) return true;
    if (!haltAndRelease(*hal_, plan_.dual, [&] { return accessible(); })) return false;
    xinPending_ = false;
    return true;
  }

  // Use the same checked SID selection for diagnostics and DMA admission.
  DisplaySmmuSnapshot probeDisplaySmmu() const
  {
    DisplaySmmuSnapshot out{};
    DpMappingRoutes routes{};
    if (!hal_ || !hal_->hasSmmu() || !readDpMappingRoutes(*hal_, routes)) return out;
    const auto &entry = routes.streams[0];
    out.valid = out.unique = true;
    out.smrIdx = entry.group;
    out.smr = entry.smr;
    out.s2cr = entry.s2cr;
    if (!entry.bank.read) return out;
    out.bank = entry.s2cr & 0xffu;
    out.cbOff = routes.cbOffset(0);
    out.cbar = entry.bank.cbar;
    out.cba2r = entry.bank.cba2r;
    out.sctlr = entry.bank.sctlr;
    out.tcr = entry.bank.tcr;
    out.ttbr0 = (uint64_t(entry.bank.ttbr0hi & 0xffffu) << 32) | entry.bank.ttbr0lo;
    out.fsr = entry.bank.fsr;
    uint32_t lo = 0, hi = 0;
    if (!hal_->readSmmu(out.cbOff + kSmmuCbFarLo, lo) || !hal_->readSmmu(out.cbOff + kSmmuCbFarHi, hi)) return {};
    out.far = (uint64_t(hi) << 32) | lo;
    out.cbRead = true;
    return out;
  }

  bool activeScanoutValid()
  {
    uint32_t fail = 0, routeFail = 0, latchFail = 0;
    if (!dpuActive_) fail |= 1u << 0;
    if (!accessible()) fail |= 1u << 1;
    if (!readClockGates().canAccessDpP0()) fail |= 1u << 2;
    if (!baldur_display_smmu::current(permit_)) fail |= 1u << 3;
    if (mapping_.generation != permit_.generation) fail |= 1u << 4;
    if (!(fail & ((1u << 0) | (1u << 1)))) {
      if (!routeAvailable(*hal_, &plan_, plan_, &routeFail)) fail |= 1u << 5;
      const bool latchedOk = directScanActive_
          ? plan_.latchedAt(*hal_, directIova_, directStride_, &latchFail)
          : plan_.latched(*hal_, &latchFail);
      if (!latchedOk) fail |= 1u << 6;
      if (!(hal_->rdMdss(kIntf0 + kIntfStatus) & 1u)) fail |= 1u << 7;
    }
    if (!readClockGates().canAccessDpLink() ||
        !(hal_->rdDpLink(kLinkMainlinkReady) & kMainlinkReadyForVideo)) fail |= 1u << 8;
    if (!fail) {
      DpMappingRoutes current{};
      if (!readDpMappingRoutes(*hal_, current)) fail |= 1u << 9;
      else if (!sameDpMappingRoutes(mapping_.routes, current)) fail |= 1u << 10;
      else {
        for (const auto &entry : current.streams)
          if (entry.bank.fsr & kSmmuFsrFaults) fail |= 1u << 11;
      }
    }
    lastScanoutFailMask_ = fail;
    lastRouteFailMask_ = routeFail;
    lastLatchFailMask_ = latchFail;
    return fail == 0u;
  }

  bool soleSplashUser(const DpMappingRoutes &routes) const
  {
    if (!routes.exclusiveDisplayBank(3) || !accessible()) return false;
    for (const auto &entry : routes.streams) {
      if ((entry.s2cr & 0x300ffu) != 3u || !entry.bank.read ||
          ((entry.bank.cbar >> 16) & 3u) != 1u || !(entry.bank.sctlr & kSmmuSctlrM)) return false;
    }
    // A display-wide context is never changed while the panel or a different
    // DPU client is fetching, even if DP is the only software reader.
    for (unsigned n = 0; n < 6u; ++n) {
      if (n == 1u) continue;
      const uint32_t base = kCtl0 + n * kCtlStride;
      if (hal_->rdMdss(base + kCtlIntfActive) || hal_->rdMdss(base + kCtlPipeActive) ||
          hal_->rdMdss(base + kCtlFetchActive) || hal_->rdMdss(base + kCtlWbActive) ||
          hal_->rdMdss(base + kCtlCwbActive) || hal_->rdMdss(base + kCtlFlush)) return false;
    }
    for (unsigned n = 1; n < 4; ++n)
      if (hal_->rdMdss(kIntf0 + n * (kIntf1 - kIntf0) + kIntfTimingEn) & 1u) return false;
    return routeAvailable(*hal_, &plan_, plan_);
  }

  // The existing ABL splash-only recovery is restricted to a new translation
  // fault in a previously proven range. The RGB10 route is always read-only.
  bool recoverSplashSmmuFaultIfNeeded(ActiveStreamSnapshot &snap)
  {
    using namespace baldur_display_smmu;
    const auto &sm = snap.smmu;
    if (plan_.experimental || plan_.format != DpPixelFormat::Rgb8 || !sm.cbRead || sm.bank != 3u ||
        permit_.context != Context::boot || !mapping_.valid || mapping_.begin < kSplashRegionBase ||
        mapping_.end > kSplashRegionEnd || sm.far < mapping_.begin || sm.far >= mapping_.end ||
        (sm.fsr & kSmmuFsrFaults) != (kSmmuFsrSs | (1u << 1)) ||
        !soleSplashUser(mapping_.routes) || !upgrade(permit_)) return false;
    const auto recover = [&]() {
      DpMappingRoutes now{};
      if (!readDpMappingRoutes(*hal_, now) || !sameDpMappingRoutes(mapping_.routes, now) || !soleSplashUser(now))
        return false;
      const auto live = probeDisplaySmmu();
      if (!live.cbRead || live.cbOff != sm.cbOff || live.far != sm.far || live.fsr != sm.fsr) return false;
      const uint32_t cb = sm.cbOff;
      // ABL CB3 stall termination precedes FSR W1C. Gunyah requires nonzero
      // TLBIALL/TLBSYNC stores. No SMR, S2CR or other bank is modified.
      hal_->wrSmmu(cb + kSmmuCbSctlr, sm.sctlr & ~(kSmmuSctlrM | kSmmuSctlrCfcfg));
      hal_->wrSmmu(cb + kSmmuCbResume, 1u);
      hal_->wrSmmu(cb + kSmmuCbFsr, sm.fsr & kSmmuFsrFaults);
      hal_->wrSmmu(cb + kSmmuCbTlbiAll, 0xffffffffu);
      hal_->wrSmmu(cb + kSmmuCbTlbSync, 0xffffffffu);
      for (unsigned i = 0; i < 100; ++i) {
        uint32_t status = 0;
        if (!hal_->readSmmu(cb + kSmmuCbTlbStatus, status)) return false;
        if (!(status & 1u)) {
          DpMappingRoutes post{};
          if (!readDpMappingRoutes(*hal_, post)) return false;
          for (auto &entry : now.streams) entry.bank.sctlr &= ~(kSmmuSctlrM | kSmmuSctlrCfcfg);
          return sameDpMappingRoutes(now, post);
        }
        hal_->delayUs(5);
      }
      return false;
    };
    const bool ok = recover();
    downgrade(permit_);
    if (!ok || !validateMapping(plan_, mapping_)) return false;
    refreshActiveTelemetry(snap);
    snap.smmuRecovered = snap.intf0FrameDelta && !snap.intf0Underrun && activeScanoutValid();
    return snap.smmuRecovered;
  }

  void refreshActiveTelemetry(ActiveStreamSnapshot &snap)
  {
    const ClockGates g = readClockGates();
    if (g.mdssGdscOn()) {
      snap.pxl0Cfg = hal_->rdDispCc(kCcDpPixel0Rcg + kRcgCfg);
      snap.pxl0M = hal_->rdDispCc(kCcDpPixel0Rcg + kRcgM);
      snap.pxl0N = hal_->rdDispCc(kCcDpPixel0Rcg + kRcgN);
      snap.linkDiv = hal_->rdDispCc(kCcDpLinkDiv);
    }
    if (g.canAccessDpLink()) {
      snap.dpMainlinkCtrl = hal_->rdDpLink(kLinkMainlinkCtrl);
      snap.mainlinkReady = (hal_->rdDpLink(kLinkMainlinkReady) & kMainlinkReadyForVideo) != 0;
    }
    if (g.canAccessDpP0()) {
      snap.dpP0TimingEn = hal_->rdDpP0(kP0TimingEngineEn);
    }
    if (!snap.tpg && g.canAccessMdss()) {
      // Clear ONLY INTF0 underrun/vsync status bits (24/25) — NEVER touch built-in panel INTF1/INTF2 bits (26..29).
      hal_->wrMdss(kMdpTopIntrClear, kMdpTopIntrIntf0Underrun | kMdpTopIntrIntf0Vsync);
      const uint32_t fc1 = hal_->rdMdss(kIntf0 + kIntfFrameCount);
      hal_->delayUs(50000); // 50 ms live frame-rate & underrun verification (~3 frames @ 60 Hz)
      if (!accessible()) { snap.valid = false; return; }
      const uint32_t fc2 = hal_->rdMdss(kIntf0 + kIntfFrameCount);
      const uint32_t topIntr = hal_->rdMdss(kMdpTopIntrStatus);
      snap.dpPhySel = hal_->rdMdss(kMdpTopDpPhyIntfSel);
      snap.intf0Status = hal_->rdMdss(kIntf0 + kIntfStatus);
      snap.intf0FrameCount = fc2;
      snap.intf0FrameDelta = fc2 - fc1;
      snap.intf0LineCount = hal_->rdMdss(kIntf0 + kIntfLineCount);
      snap.intf0Cfg2 = hal_->rdMdss(kIntf0 + kIntfConfig2);
      snap.intf0AlignCtrl = hal_->rdMdss(kIntf0 + kIntfTimingAlignCtrl);
      snap.intf0Mux = hal_->rdMdss(kIntf0 + kIntfMux);
      const uint32_t hTotal = hal_->rdMdss(kIntf0 + kIntfHsyncCtl) >> 16;
      const uint32_t urRaw = hal_->rdMdss(kIntf0 + kIntfUnderrunLineCount);
      snap.intf0UrLine = hTotal ? (urRaw / hTotal) : urRaw;
      snap.intf0Underrun = (topIntr & kMdpTopIntrIntf0Underrun) != 0;
      snap.intf0Vsync = (topIntr & kMdpTopIntrIntf0Vsync) != 0;
      snap.pp2PpbFifo = hal_->rdMdss(kPp2 + kPpPpbFifoSize);
      snap.pp3PpbFifo = dualLmActive_ ? hal_->rdMdss(kPp3 + kPpPpbFifoSize) : 0u;
      snap.ctl1Flush = hal_->rdMdss(kCtl1 + kCtlFlush);
      snap.ctl1Master = hal_->rdMdss(kCtl1 + kCtlIntfMaster);
      snap.dma0CurAddr = hal_->rdMdss(kDma0Rec0 + kRecCurrentSrc0Addr);
      snap.dma1CurAddr = dualLmActive_ ? hal_->rdMdss(kDma1Rec0 + kRecCurrentSrc0Addr) : 0u;
      snap.vig0OpMode = hal_->rdMdss(kVig0Rec0 + kRecOpMode);
      snap.vbifRdLim0 = hal_->rdVbif(kVbifInRdLimConf0);
      snap.vbifRdLim1 = hal_->rdVbif(kVbifInRdLimConf0 + 4u);
      snap.vbifMem0 = hal_->rdVbif(kVbifOutAxiAmemtypeConf0);
      snap.vbifQosRp0 = hal_->rdVbif(kVbifQosRpRemapBase);
    }
    snap.smmu = probeDisplaySmmu();
  }

  bool captureActiveSnapshot(DpLink link, const DpExternalTiming &mode,
                             uint32_t dpTu, uint32_t validBoundary, uint32_t validBoundary2, bool tpg)
  {
    ActiveStreamSnapshot snap{};
    snap.valid = true;
    snap.dualLm = dualLmActive_;
    snap.wideBus = wideBusActive_;
    snap.tpg = tpg;
    snap.linkRateKhz = link.rateKhz;
    snap.lanes = link.lanes;
    snap.modeW = mode.horizontal.active;
    snap.modeH = mode.vertical.active;
    snap.modePixelHz = mode.pixelHz;
    snap.fbIova = scanout_.fbIova;
    snap.fbW = scanout_.fbWidth;
    snap.fbH = scanout_.fbHeight;
    snap.fbStride = scanout_.fbStride;
    snap.tuReg = dpTu;
    snap.vbReg = validBoundary;
    snap.vb2Reg = validBoundary2;
    snap.bpc = tpg ? 8u : dpPixelFormatInfo(plan_.format).bpc;
    snap.srcFormat = tpg ? 0u : plan_.srcFormat;
    refreshActiveTelemetry(snap);
    lastStm6Flags_ = 0;
    if (!snap.valid) lastStm6Flags_ |= 1u << 0;
    if (!snap.mainlinkReady) lastStm6Flags_ |= 1u << 1;
    if (!snap.valid || !snap.mainlinkReady) return false;
    if (!tpg) {
      if (snap.smmu.fsr & kSmmuFsrFaults) {
        if (!recoverSplashSmmuFaultIfNeeded(snap)) {
          lastStm6Flags_ |= (1u << 2) | (1u << 6);
          return quarantine();
        }
      }
      if (!snap.intf0FrameDelta) lastStm6Flags_ |= 1u << 3;
      if (snap.intf0Underrun) lastStm6Flags_ |= 1u << 4;
      const bool scanOk = activeScanoutValid();
      if (!scanOk) lastStm6Flags_ |= 1u << 5;
      if (!snap.intf0FrameDelta || snap.intf0Underrun || !scanOk) return false;
    }
    if (busy()) candidate_ = snap;
    else lastActive_ = snap;
    return true;
  }

  void programDpP0Tpg(const DpExternalTiming &mode)
  {
    const uint32_t hTotal = mode.horizontal.total;
    const uint32_t vTotal = mode.vertical.total;
    const uint32_t hStart = mode.horizontal.syncWidth + mode.horizontal.backPorch;
    const uint32_t hEnd = hStart + mode.horizontal.active - 1u;
    const uint32_t vStart = (mode.vertical.syncWidth + mode.vertical.backPorch) * hTotal + hStart;
    const uint32_t vEnd = (vTotal - mode.vertical.frontPorch) * hTotal - mode.horizontal.frontPorch - 1u;

    hal_->wrDpP0(kP0HsyncCtl, (hTotal << 16) | mode.horizontal.syncWidth);
    hal_->wrDpP0(kP0VsyncPeriodF0, vTotal * hTotal);
    hal_->wrDpP0(kP0VsyncWidthF0, mode.vertical.syncWidth * hTotal);
    hal_->wrDpP0(kP0VsyncPeriodF1, 0u);
    hal_->wrDpP0(kP0VsyncWidthF1, 0u);
    hal_->wrDpP0(kP0DisplayHctl, (hEnd << 16) | hStart);
    hal_->wrDpP0(kP0ActiveHctl, 0u);
    hal_->wrDpP0(kP0DisplayVStartF0, vStart);
    hal_->wrDpP0(kP0DisplayVEndF0, vEnd);
    hal_->wrDpP0(kP0DisplayVStartF1, 0u);
    hal_->wrDpP0(kP0DisplayVEndF1, 0u);
    hal_->wrDpP0(kP0ActiveVStartF0, 0u);
    hal_->wrDpP0(kP0ActiveVEndF0, 0u);
    hal_->wrDpP0(kP0ActiveVStartF1, 0u);
    hal_->wrDpP0(kP0ActiveVEndF1, 0u);
    hal_->wrDpP0(kP0PolarityCtl, 0u);
    hal_->wrDpP0(kP0TpgMain, kP0TpgCheckerboard);
    hal_->wrDpP0(kP0TpgVideoConfig, kP0TpgVideoRgb8);
    hal_->wrDpP0(kP0BistEnable, 1u);
    const uint32_t te = hal_->rdDpP0(kP0TimingEngineEn);
    hal_->wrDpP0(kP0TimingEngineEn, te | kP0TimingEngineDpuEn | 1u);
  }

  // Configure VBIF RT OT read limit, non-coherent memtype, and RT QoS remap for one SSPP XIN.
  // Strictly RMWs ONLY the target XIN bitfields (DMA0=XIN 1, DMA1=XIN 5); never disturbs panel XIN 0/4.
  void programVbifXin(uint32_t xin)
  {
    if (!hal_ || xin >= 16u) return;
    // 1. VBIF_IN_RD_LIM_CONF0..3 (+0x0b0): 8-bit OT read limit = 0x28 (live-fdt.dtb).
    const uint32_t rdLimOff = kVbifInRdLimConf0 + (xin & ~3u);
    const uint32_t rdLimShift = (xin & 3u) * 8u;
    uint32_t v = hal_->rdVbif(rdLimOff);
    v = (v & ~(0xffu << rdLimShift)) | (kVbifDefaultOtRdLimit << rdLimShift);
    hal_->wrVbif(rdLimOff, v);

    // 2. VBIF_OUT_AXI_AMEMTYPE_CONF0/1 (+0x160/+0x164): 3-bit memtype = 3 (live-fdt.dtb).
    const uint32_t memOff = kVbifOutAxiAmemtypeConf0 + ((xin >= 8u) ? 4u : 0u);
    const uint32_t memShift = (xin & 7u) * 4u;
    v = hal_->rdVbif(memOff);
    v = (v & ~(0x7u << memShift)) | (kVbifMemtypeNc << memShift);
    hal_->wrVbif(memOff, v);

    // 3. VBIF_QOS_RP_REMAP (+0x550) & VBIF_QOS_LVL_REMAP (+0x590): 8 RT levels (live-fdt.dtb).
    static constexpr uint32_t kQosRtRemap[8] = {4u, 4u, 5u, 5u, 5u, 5u, 5u, 6u};
    const uint32_t xinWord = (xin >> 1) & 4u;
    const uint32_t qosShift = (xin & 7u) * 4u;
    for (uint32_t lvl = 0; lvl < 8u; ++lvl) {
      const uint32_t rpOff = kVbifQosRpRemapBase + xinWord + (lvl << 3);
      v = hal_->rdVbif(rpOff);
      v = (v & ~(0x7u << qosShift)) | (kQosRtRemap[lvl] << qosShift);
      hal_->wrVbif(rpOff, v);

      const uint32_t lvlOff = kVbifQosLvlRemapBase + xinWord + (lvl << 3);
      v = hal_->rdVbif(lvlOff);
      v = (v & ~(0x7u << qosShift)) | (kQosRtRemap[lvl] << qosShift);
      hal_->wrVbif(lvlOff, v);
    }
  }

  void programDmaRec0(uint32_t cmnBase, uint32_t recBase, uint32_t fmt, uint32_t unpack, uint32_t imgW, uint32_t imgH,
                      uint32_t srcW, uint32_t srcH, uint32_t srcX, uint32_t srcY,
                      uint32_t outX, uint32_t outY, uint32_t fbIova, uint32_t stride,
                      uint32_t dangerLut, uint32_t safeLut, uint32_t creq0, uint32_t creq1, uint32_t qosCtrl)
  {
    // Solo rect mode + mirror live VIG0 QoS LUTs (with Linux linear fallbacks) so DMA never starves.
    hal_->wrMdss(cmnBase + kSsppCmnMultiRecOpMode, 0u);
    hal_->wrMdss(cmnBase + kSsppCmnDangerLut, dangerLut ? dangerLut : kSsppDefaultDangerLut);
    hal_->wrMdss(cmnBase + kSsppCmnSafeLut, safeLut ? safeLut : kSsppDefaultSafeLut);
    hal_->wrMdss(cmnBase + kSsppCmnCreqLut0, creq0 ? creq0 : kSsppDefaultCreqLut0);
    hal_->wrMdss(cmnBase + kSsppCmnCreqLut1, creq1 ? creq1 : kSsppDefaultCreqLut1);
    hal_->wrMdss(cmnBase + kSsppCmnQosCtrl, qosCtrl ? qosCtrl : kSsppQosDangerSafeEn);

    hal_->wrMdss(recBase + kRecSrcFormat, fmt);
    hal_->wrMdss(recBase + kRecUnpackPattern, unpack);
    // Unscaled 1:1 linear DMA pipes MUST NOT assert MDSS_MDP_OP_PE_OVERRIDE (BIT 31) without full
    // SW_PIX_EXT_*_REQ_PIXELS programming; OP_MODE=0 lets DPU 13.0 fetch exact SRC_SIZE cleanly.
    hal_->wrMdss(recBase + kRecOpMode, 0u);
    hal_->wrMdss(recBase + kRecImgSize, (imgH << 16) | imgW);
    hal_->wrMdss(recBase + kRecSrcSize, (srcH << 16) | srcW);
    hal_->wrMdss(recBase + kRecSrcXy, (srcY << 16) | srcX);
    hal_->wrMdss(recBase + kRecOutSize, (srcH << 16) | srcW);
    hal_->wrMdss(recBase + kRecOutXy, (outY << 16) | outX);
    hal_->wrMdss(recBase + kRecSwPixExtLr, 0u);
    hal_->wrMdss(recBase + kRecSwPixExtTb, 0u);
    hal_->wrMdss(recBase + kRecSwPixExtLrOdx, 0u);
    hal_->wrMdss(recBase + kRecSwPixExtTbOdx, 0u);
    hal_->wrMdss(recBase + kRecSrc0Addr, fbIova);
    hal_->wrMdss(recBase + kRecYStride0, stride);
    hal_->wrMdss(recBase + kRecYStride1, 0u);
    // Always enable 64-line CDP preload on linear DMA scanout (both RGB8 and RGB10)
    // to prevent INTF0 FIFO underflow (solid red screen) under DDR contention.
    hal_->wrMdss(recBase + kRecCdpCntl, kRecCdpPreload64Enable);
    hal_->wrMdss(recBase + kRecDecimation, 0u);
    hal_->wrMdss(recBase + kRecUbwcErrorStatus, 1u << 31);
  }

  void programLayerMixerV12(uint32_t lmBase, uint32_t lmW, uint32_t lmH, bool rightMixer, uint32_t stage0FgSrcSel)
  {
    hal_->wrMdss(lmBase + kLmOpMode, rightMixer ? kLmOpModeSplitRight : 0u);
    hal_->wrMdss(lmBase + kLmOutSize, (lmH << 16) | lmW);
    hal_->wrMdss(lmBase + kLmBgSrcSel, kLmSrcSelResetV12); // solid border background
    hal_->wrMdss(lmBase + kLmBorder0, 0u);
    hal_->wrMdss(lmBase + kLmBorder1, 0u);
    // Stage 0: opaque constant-alpha foreground (DPU >= v12 10-bit alpha: fg=0x3ff in [31:16], bg=0 in [15:0]).
    hal_->wrMdss(lmBase + kLmStage0 + kLmBlendOp, 0x00000100u); // FG_ALPHA_FG_CONST | BG_ALPHA_BG_CONST
    hal_->wrMdss(lmBase + kLmStage0 + kLmFgSrcSel, stage0FgSrcSel);
    hal_->wrMdss(lmBase + kLmStage0 + kLmConstAlpha, kLmConstAlphaOpaqueV12);
    // Clear unused stages 1..10 so no stale bootloader pipe stays staged on LM2/LM3.
    for (uint32_t s = 1; s < kLmMaxBlendStages; ++s) {
      hal_->wrMdss(lmBase + kLmStage0 + s * kLmStageStride + kLmFgSrcSel, kLmSrcSelResetV12);
    }
  }

  bool programDpu13PipesAndMixers(uint32_t outW, uint32_t outH)
  {
    // Only QoS is inherited. The registered GOP producer owns pixel packing.
    const uint32_t danger = hal_->rdMdss(kVig0 + kSsppCmnDangerLut);
    const uint32_t safe = hal_->rdMdss(kVig0 + kSsppCmnSafeLut);
    const uint32_t creq0 = hal_->rdMdss(kVig0 + kSsppCmnCreqLut0);
    const uint32_t creq1 = hal_->rdMdss(kVig0 + kSsppCmnCreqLut1);
    const uint32_t qos = hal_->rdMdss(kVig0 + kSsppCmnQosCtrl);
    const auto &fb = plan_.fb;
    for (unsigned i = 0; i < (plan_.dual ? 2u : 1u); ++i) {
      const auto &p = plan_.pipes[i];
      const uint32_t rec = i ? kDma1Rec0 : kDma0Rec0;
      programDmaRec0(i ? kDma1 : kDma0, rec, plan_.srcFormat, plan_.unpack, fb.fbWidth, fb.fbHeight,
                     p.width, p.height, p.srcX, 0, p.outX, p.outY, fb.fbIova, fb.fbStride,
                     danger, safe, creq0, creq1, qos);
      programLayerMixerV12(i ? kLm3 : kLm2, plan_.dual ? outW / 2 : outW, outH, i != 0, 0xc000u | i);
    }
    if (plan_.dual) {
      hal_->wrMdss(kMerge3d1 + kMerge3dMux, 0u);
      hal_->wrMdss(kMerge3d1 + kMerge3dMode, kMerge3dModeHRowInt);
    }
    return true;
  }

  // Only an address change between disjoint, identically laid-out windows
  // can bypass a full stop. The original splash stays physically reserved.
  bool updateDpu13ScanoutLive(const DpExternalTiming &mode, DpPixelFormat format)
  {
    ScanoutPlan next{};
    if (!prepareCandidate(mode, format, next) || !plan_.sameLayout(next) || !plan_.disjoint(next) ||
        !validateMapping(next, mapping_)) return false;
    plan_ = next;
    const uint32_t frame = hal_->rdMdss(kIntf0 + kIntfFrameCount);
    hal_->wrMdss(kDma0Rec0 + kRecSrc0Addr, plan_.fb.fbIova);
    if (plan_.dual) hal_->wrMdss(kDma1Rec0 + kRecSrc0Addr, plan_.fb.fbIova);
    windowFetched_ = true;
    hal_->wrMdss(kCtl1 + kCtlFlush, (1u << 17) | (plan_.dmaMask() << 11));
    return captureActiveSnapshot(activeLink_, mode, lastActive_.tuReg, lastActive_.vbReg, lastActive_.vb2Reg, false) &&
           candidate_.intf0FrameCount != frame;
  }

  // Level 4: DPU 13.0 external DP SST scanout path via CTL1 -> INTF0.
  //   - Single-LM (DMA0 REC0 -> LM2 -> PINGPONG_2 -> INTF0): widths <= 2560 AND pixel clock within
  //     single-LM MDP clock capacity (90% of live MDP core clock; e.g. 532 MHz -> 478.8 MHz).
  //   - Dual-LM split (DMA0/DMA1 REC0 -> LM2/LM3 -> MERGE_3D_1 -> INTF0): widths > 2560 (e.g.
  //     3440x1440, 3840x2160) OR high-refresh modes exceeding single-LM MDP throughput (e.g.
  //     2560x1440 @ 120/144/165/170/185 Hz = 483..734 MHz on a 532 MHz MDP clock), avoiding
  //     continuous INTF0 underrun (solid red screen).
  // Strictly verifies built-in panel CTL0 does NOT claim INTF0, DMA0, or (if dual-LM) DMA1 before any write!
  bool enableDpu13Scanout(const DpExternalTiming &mode, bool wideBus, bool dualLm)
  {
    const ClockGates g = readClockGates();
    if (!g.canAccessMdss() || !g.mdssMdpOn()) {
      status_ = EngineStatus::Unclocked;
      return false;
    }

    const uint32_t outW = mode.horizontal.active;
    const uint32_t outH = mode.vertical.active;
    if (!baldur_display_smmu::current(permit_) || !routeAvailable(*hal_, nullptr, plan_, &lastRouteFailMask_)) {
      status_ = EngineStatus::DpuConflict;
      return false;
    }
    lastRouteFailMask_ = 0u;
    const uint32_t phy = hal_->rdMdss(kMdpTopDpPhyIntfSel);
    if (!(phy & kDp0RouteMask)) hal_->wrMdss(kMdpTopDpPhyIntfSel, phy | kMdpDpPhyIntfSelDp0);

    // 2. Program VBIF RT QoS/OT/memtype for DMA0 (XIN 1) and DMA1 (XIN 5) so 165 Hz built-in panel VIG0/VIG1
    //    (XIN 0/4) cannot starve external DP DMA fetches on DDR, and size PINGPONG_2/3 latency FIFOs (DPU 13.0).
    programVbifXin(kDma0XinId);
    if (dualLm) programVbifXin(kDma1XinId);

    const uint32_t numPp = dualLm ? 2u : 1u;
    const uint32_t ppbFifo = ((outW * kPpbBufMaxLines / numPp) / 4u) & 0xfffu;
    hal_->wrMdss(kPp2 + kPpPpbFifoSize, ppbFifo);
    if (dualLm) hal_->wrMdss(kPp3 + kPpPpbFifoSize, ppbFifo);

    // 3. Program DMA SSPP(s) and Layer Mixer(s) (LM2 alone or LM2 + LM3 + MERGE_3D_1).
    if (!programDpu13PipesAndMixers(outW, outH)) return false;
    // DP_MAINLINK_CTRL clears kMainlinkFlushSdePeriph (3 << 23), matching Linux msm_dp_needs_periph_flush()==false
    // and stock SM8850 sde_encoder_phys_vid_enable; do not assert CTL_FLUSH bit 30 (PERIPH_FLUSH) or it stays stuck.
    const uint32_t flushMask = (1u << 17) | (1u << 31) | plan_.flushMask();

    // 4. Program INTF0 (MDSS +0x18e000, DP video mode timing engine matching dpu_encoder_phys_vid + dpu_hw_intf).
    uint32_t intfW = outW;
    uint32_t hbp = mode.horizontal.backPorch;
    uint32_t hfp = mode.horizontal.frontPorch;
    uint32_t hsw = mode.horizontal.syncWidth;
    uint32_t vbp = mode.vertical.backPorch;
    uint32_t vfp = mode.vertical.frontPorch;
    const uint32_t vsw = mode.vertical.syncWidth;
    if (wideBus) {
      // dpu_encoder_phys_vid.c: DP widebus shifts porches to bottom-right and halves horizontal timing in 2ppc.
      hbp += hfp;
      hfp = 0u;
      vbp += vfp;
      vfp = 0u;
      intfW >>= 1;
      hbp >>= 1;
      hsw >>= 1;
    }
    const uint32_t hTotal = hsw + hbp + intfW + hfp;
    const uint32_t vTotal = vsw + vbp + outH + vfp;
    const uint32_t hStart = hsw + hbp;
    const uint32_t hEnd = hStart + intfW - 1u;
    const uint32_t vStart = (vsw + vbp) * hTotal + hStart;
    const uint32_t vEnd = (vTotal - vfp) * hTotal - hfp - 1u;
    const uint32_t hctl = (hEnd << 16) | hStart;
    const uint32_t pol = (mode.vertical.positiveSync ? 0u : 2u) | (mode.horizontal.positiveSync ? 0u : 1u);

    hal_->wrMdss(kIntf0 + kIntfTimingEn, 0u);
    // Preserve INTF_MUX bits [19:16] = 0xf (NONE) while binding primary [3:0] = 2 (PINGPONG_2),
    // matching stock sde_hw_intf_bind_pingpong_blk (0x000f0002; never zero [19:16] onto panel PP0!).
    const uint32_t curMux = hal_->rdMdss(kIntf0 + kIntfMux);
    hal_->wrMdss(kIntf0 + kIntfMux, (curMux & ~kIntfMuxMask) | kIntfMuxPp2);
    hal_->wrMdss(kIntf0 + kIntfHsyncCtl, (hTotal << 16) | hsw);
    hal_->wrMdss(kIntf0 + kIntfVsyncPeriodF0, vTotal * hTotal);
    hal_->wrMdss(kIntf0 + kIntfVsyncWidthF0, vsw * hTotal);
    hal_->wrMdss(kIntf0 + kIntfDispHctl, hctl);
    hal_->wrMdss(kIntf0 + kIntfDispDataHctl, hctl);
    // Match Linux dpu_hw_intf.c: with no border (active == display), leave ACTIVE_* = 0 and INTF_CONFIG = 0!
    // Setting INTF_CFG_ACTIVE_V_EN with widebus vfp=0 overflows ACTIVE_V_END_F0 past VSYNC_PERIOD_F0.
    hal_->wrMdss(kIntf0 + kIntfActHctl, 0u);
    hal_->wrMdss(kIntf0 + kIntfActDataHctl, 0u);
    hal_->wrMdss(kIntf0 + kIntfDispVStartF0, vStart);
    hal_->wrMdss(kIntf0 + kIntfDispVEndF0, vEnd);
    hal_->wrMdss(kIntf0 + kIntfActVStartF0, 0u);
    hal_->wrMdss(kIntf0 + kIntfActVEndF0, 0u);
    hal_->wrMdss(kIntf0 + kIntfBorderColor, 0u);
    hal_->wrMdss(kIntf0 + kIntfUnderflowColor, 0xff0000ffu);
    hal_->wrMdss(kIntf0 + kIntfHsyncSkew, 0u);
    hal_->wrMdss(kIntf0 + kIntfPolarityCtl, pol);
    // dpu_hw_intf.c:212–222 keeps the RGB interface code; the REC DX
    // bit selects 10-bit components and DP CFG/MISC carry the wire depth.
    hal_->wrMdss(kIntf0 + kIntfPanelFormat, dpPixelFormatInfo(plan_.format).panelFormat);
    hal_->wrMdss(kIntf0 + kIntfProgFetchStart, 0u);
    hal_->wrMdss(kIntf0 + kIntfConfig, 0u);
    // Match mainline tb323fu-linux dpu_hw_intf.c and live ABL i1_cfg2 (0x1111, BIT(28)=0): DATA_HCTL_EN | WIDEBUS.
    hal_->wrMdss(kIntf0 + kIntfConfig2, kIntfCfg2DataHctlEn | (wideBus ? kIntfCfg2WideBus : 0u));
    hal_->wrMdss(kIntf0 + kIntfCountEn, 0x3u);

    // 5. Commit CTL1 (MDSS +0x21000) video mode: flush BEFORE enabling INTF0 timing engine (dpu_encoder_phys_vid.c).
    hal_->wrMdss(kCtl1 + kCtlTop, 0xf0000000u);
    hal_->wrMdss(kCtl1 + kCtlIntfActive, 1u << kIntfDp);
    hal_->wrMdss(kCtl1 + kCtlMerge3dActive, dualLm ? (1u << 1) : 0u);
    hal_->wrMdss(kCtl1 + kCtlIntfMaster, 1u << kIntfDp);
    // Record ownership before a CTL write can expose the first fetch.
    dualLmActive_ = dualLm;
    dpuActive_ = true;
    windowFetched_ |= plan_.registered;
    hal_->wrMdss(kCtl1 + kCtlFetchActive, plan_.dmaMask());
    hal_->wrMdss(kCtl1 + kCtlPipeActive, plan_.dmaMask());
    hal_->wrMdss(kCtl1 + kCtlLayerActive, plan_.layerMask());
    if (dualLm) hal_->wrMdss(kCtl1 + kCtlMerge3dFlush, 1u << 1);
    hal_->wrMdss(kCtl1 + kCtlIntfFlush, 1u << kIntfDp);
    hal_->wrMdss(kCtl1 + kCtlFlush, flushMask);
    hal_->wrMdss(kIntf0 + kIntfTimingEn, 1u);
    hal_->wrMdss(kIntf0 + kIntfTimingAlignCtrl, kIntfTimingAlignVideo);

    return true;
  }

  bool disableDpu13Scanout()
  {
    if (!dpuActive_) return true;
    if (!accessible() || !baldur_display_smmu::current(permit_) ||
        !routeAvailable(*hal_, &plan_, plan_, &lastRouteFailMask_))
      return false;
    const uint32_t frame = hal_->rdMdss(kIntf0 + kIntfFrameCount);
    hal_->wrMdss(kCtl1 + kCtlFetchActive, 0u);
    hal_->wrMdss(kCtl1 + kCtlPipeActive, 0u);
    hal_->wrMdss(kCtl1 + kCtlLayerActive, 0u);
    hal_->wrMdss(kCtl1 + kCtlFlush, (1u << 17) | plan_.flushMask());
    // Two 24 Hz frames allow the CTL latch; another two periods cover the
    // timing stop boundary and status deassertion (INTF_STATUS bit 0).
    const auto wait = [&](unsigned ms, auto done) {
      for (unsigned i = 0; i < ms; ++i) {
        if (!accessible()) return false;
        if (done()) return true;
        hal_->delayUs(1000);
      }
      return false;
    };
    if (!wait(84, [&] {
          return !hal_->rdMdss(kCtl1 + kCtlFlush) && hal_->rdMdss(kIntf0 + kIntfFrameCount) != frame &&
                 !hal_->rdMdss(kCtl1 + kCtlFetchActive) && !hal_->rdMdss(kCtl1 + kCtlPipeActive) &&
                 !hal_->rdMdss(kCtl1 + kCtlLayerActive);
        })) return false;
    hal_->wrMdss(kIntf0 + kIntfTimingAlignCtrl, 0u);
    hal_->wrMdss(kIntf0 + kIntfTimingEn, 0u);
    if (!wait(168, [&] {
          return !(hal_->rdMdss(kIntf0 + kIntfStatus) & 1u) && !hal_->rdMdss(kIntf0 + kIntfTimingEn);
        })) return false;
    const uint32_t mux = hal_->rdMdss(kIntf0 + kIntfMux);
    if ((mux & kIntfMuxMask) != kIntfMuxPp2) return false;
    hal_->wrMdss(kIntf0 + kIntfMux, (mux & ~kIntfMuxMask) | kIntfMuxNone);
    hal_->wrMdss(kLm2 + kLmStage0 + kLmFgSrcSel, kLmSrcSelResetV12);
    if (dualLmActive_) {
      hal_->wrMdss(kLm3 + kLmStage0 + kLmFgSrcSel, kLmSrcSelResetV12);
      hal_->wrMdss(kMerge3d1 + kMerge3dMode, 0u);
      hal_->wrMdss(kMerge3d1 + kMerge3dMux, 0u);
      hal_->wrMdss(kCtl1 + kCtlMerge3dFlush, 1u << 1);
    }
    hal_->wrMdss(kCtl1 + kCtlMerge3dActive, 0u);
    hal_->wrMdss(kCtl1 + kCtlIntfActive, 0u);
    hal_->wrMdss(kCtl1 + kCtlIntfMaster, 0u);
    hal_->wrMdss(kCtl1 + kCtlIntfFlush, 1u << kIntfDp);
    hal_->wrMdss(kCtl1 + kCtlFlush, (1u << 17) | (1u << 31) | (dualLmActive_ ? (1u << 23) : 0u));
    if (!wait(84, [&] { return !hal_->rdMdss(kCtl1 + kCtlFlush); })) return false;
    xinPending_ = plan_.experimental;
    dualLmActive_ = wideBusActive_ = dpuActive_ = false;
    directScanActive_ = false;
    directIova_ = 0;
    directStride_ = 0;
    return true;
  }

  bool xinPending_ = false, managed_ = false, rgb10_ = false, registeredSource_ = false, windowFetched_ = false;
  bool quarantined_ = false, candidateReady_ = false, liveHandoff_ = false;
  bool directScanActive_ = false, directNeedReverify_ = false;
  uint32_t directIova_ = 0, directStride_ = 0, directFaults_ = 0;
  uint64_t directTablePa_ = 0;
  bool directEnabled_ = true;
  const char *lastPrepareError_ = "ok";
  BaldurDpSmmu directSmmu_{};
  DpSoundController sound_{};
  uint32_t serviceId_ = 0, serial_ = 0;
  baldurdp::Registration window_{};
  ModeTransaction tx_{};
  ScanoutPlan plan_{};
  DpMappingProof mapping_{};
  baldur_display_smmu::Permit permit_{};
  ActiveStreamSnapshot candidate_{};
  struct {
    ScanoutPlan plan{};
    uint32_t index = 0;
    bool active = false;
  } previous_{};
  struct {
    DpExternalTiming mode{};
    DpPixelFormat format = DpPixelFormat::Rgb8;
    uint32_t length = 0;
    uint8_t edid[kEdidMaxBytes]{};
  } content_{};
  Hal *hal_ = nullptr;
  EngineLevel level_ = EngineLevel::Disabled;
  bool tpg_ = false;
  uint32_t maxWidth_ = 0;
  ScanoutConfig scanout_{};
  EngineStatus status_ = EngineStatus::Idle;
  SurveySnapshot survey_{};
  Fsa4480Snapshot fsa_{};
  PortState port_{};
  DpHotplug hotplug_{};
  DpReceiverCaps caps_{};
  EdidInfo edid_{};
  DpExternalModes modes_{};
  DpLink activeLink_{};
  DpExternalTiming activeMode_{};
  uint32_t activeModeIndex_ = 0;
  uint32_t generation_ = 0;
  uint32_t streamStartCount_ = 0;
  ActiveStreamSnapshot lastActive_{};
  TrainDiagSnapshot trainDiag_{};
  PhyDumpSnapshot phyDump_{};
  bool phyDumpCapturedThisPlug_ = false;
  uint8_t edidRaw_[kEdidMaxBlocks * kEdidBlockBytes] = {};
  uint32_t edidBytes_ = 0;
  uint32_t dpHwVersion_ = 0;
  uint32_t trainedPhyRateKhz_ = 0;
  unsigned trainedPhyLanes_ = 0;
  bool auxReady_ = false;
  bool qmpDpPowered_ = false;
  bool sinkD0Woken_ = false;
  bool inTrainRetry_ = false;
  bool linkPowered_ = false;
  bool fsaSwitchedToDp_ = false;
  bool enabledAuxClk_ = false;
  bool enabledLinkClks_ = false;
  bool enabledPixel0Clk_ = false;
  bool tpgActive_ = false;
  bool dpuActive_ = false;
  bool dualLmActive_ = false;
  bool wideBusActive_ = false;
  DpHotplugStatus lastHotplugStatus_ = DpHotplugStatus::Disconnected;
  EdidStatus lastEdidStatus_ = EdidStatus::Ok;
  uint8_t lastPhyStage_ = 0;
  uint8_t lastStreamStage_ = 0;
  uint32_t lastStm6Flags_ = 0;
  uint32_t lastScanoutFailMask_ = 0;
  uint32_t lastRouteFailMask_ = 0;
  uint32_t lastLatchFailMask_ = 0;
};

}  // namespace sm8750dp::baldur
