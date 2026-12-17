//! Timers that are used by the protocol layer and policy engine.

/// Minimum delay from the EOP of Not_Supported, Reject or Wait before
/// initiating the same message type and payload again (PD 3.3 §§7.4.5, 7.31.4.2).
pub const AMS_REPEAT_MS: u64 = 100;

/// The timer trait to implement by the user application.
pub trait Timer {
    /// Expire after the specified number of milliseconds.
    fn after_millis(milliseconds: u64) -> impl Future<Output = ()>;

    /// Override to distinguish timers with the same duration by their purpose.
    fn after_timer(_timer_type: TimerType, milliseconds: u64) -> impl Future<Output = ()> {
        Self::after_millis(milliseconds)
    }
}

use core::future::Future;

/// Types of timers that are used for timeouts.
///
/// Timer names, parameters and values per PD 3.3 v1.0 Tables 7.10 and 7.11.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TimerType {
    /// BISTContModeTimer (tBISTContMode, 30–60 ms).
    BISTContMode,
    /// ChunkingNotSupportedTimer (tChunkingNotSupported, 40–50 ms).
    ChunkingNotSupported,
    /// ChunkSenderRequestTimer (tChunkSenderRequest, 24–30 ms).
    ChunkSenderRequest,
    /// ChunkSenderResponseTimer (tChunkSenderResponse, 24–30 ms).
    ChunkSenderResponse,
    /// CRCReceiveTimer (tReceive, 0.9–1.1 ms).
    CRCReceive,
    /// DataResetFailTimer (tDataResetFail, 300–400 ms).
    DataResetFail,
    /// DataResetFailUFPTimer (tDataResetFailUFP, 450–550 ms).
    DataResetFailUFP,
    /// DiscoverIdentityTimer (tDiscoverIdentity, 40–50 ms).
    DiscoverIdentity,
    /// HardResetCompleteTimer (tHardResetComplete, 4–5 ms).
    HardResetComplete,
    /// NoResponseTimer (tNoResponse, 4.5–5.5 s).
    NoResponse,
    /// PSHardResetTimer (tPSHardReset, 25–35 ms).
    PSHardReset,
    /// PSSourceOffTimer, SPR Mode (tPSSourceOff, 750–920 ms).
    PSSourceOffSpr,
    /// PSSourceOffTimer, EPR Mode (tPSSourceOff, 1120–1400 ms).
    #[cfg(feature = "epr")]
    PSSourceOffEpr,
    /// PSSourceOnTimer, SPR Mode (tPSSourceOn, 390–480 ms).
    PSSourceOnSpr,
    /// PSTransitionTimer, SPR Mode (tPSTransition, 450–550 ms).
    PSTransitionSpr,
    /// PSTransitionTimer, EPR Mode (tPSTransition, 830–1020 ms).
    #[cfg(feature = "epr")]
    PSTransitionEpr,
    /// SenderResponseTimer (tSenderResponse, 27–50 ms per PD 3.3 v1.0).
    SenderResponse,
    /// SinkEPREnterTimer (tEnterEPR, 450–550 ms).
    #[cfg(feature = "epr")]
    SinkEPREnter,
    /// SinkEPRKeepAliveTimer (tSinkEPRKeepAlive, 0.25–0.5 s).
    #[cfg(feature = "epr")]
    SinkEPRKeepAlive,
    /// SinkPPSPeriodicTimer (tPPSRequest, max 10 s).
    SinkPPSPeriodic,
    /// SinkRequestTimer (tSinkRequest, min 100 ms).
    SinkRequest,
    /// SinkWaitCapTimer (tTypeCSinkWaitCap, 310–620 ms).
    SinkWaitCap,
    /// SourceCapabilityTimer (tTypeCSendSourceCap, 100–200 ms).
    SourceCapability,
    /// SourceEPRKeepAliveTimer (tSourceEPRKeepAlive, 0.75–1.0 s).
    #[cfg(feature = "epr")]
    SourceEPRKeepAlive,
    /// SourcePPSCommTimer (tPPSTimeout, 12–15 s).
    SourcePPSComm,
    /// SinkTxTimer (tSinkTx, 16–20 ms).
    SinkTx,
    /// SwapSourceStartTimer (tSwapSourceStart, min 20 ms).
    SwapSourceStart,
    /// VCONNDischargeTimer (tVCONNSourceDischarge, 160–240 ms).
    VCONNDischarge,
    /// VCONNOnTimer (tVCONNSourceTimeout, 100–200 ms).
    VCONNOn,
    /// VDMModeEntryTimer (tVDMWaitModeEntry, 40–50 ms).
    VDMModeEntry,
    /// VDMModeExitTimer (tVDMWaitModeExit, 40–50 ms).
    VDMModeExit,
    /// VDMResponseTimer (tVDMSenderResponse, 24–50 ms per PD 3.3 v1.0).
    VDMResponse,
}

impl TimerType {
    /// Create a new timer for a given type.
    ///
    /// Per PD 3.3 Table 7.10, the timeout is a fixed value within the specified range.
    pub fn get_timer<TIMER: Timer>(timer_type: TimerType) -> impl Future<Output = ()> {
        let milliseconds = match timer_type {
            TimerType::BISTContMode => 45,
            TimerType::ChunkingNotSupported => 45,
            TimerType::ChunkSenderRequest => 27,
            TimerType::ChunkSenderResponse => 27,
            TimerType::CRCReceive => 1,
            TimerType::DataResetFail => 350,
            TimerType::DataResetFailUFP => 500,
            TimerType::DiscoverIdentity => 45,
            TimerType::HardResetComplete => 5,
            TimerType::NoResponse => 5000,
            TimerType::PSHardReset => 30,
            TimerType::PSSourceOffSpr => 835,
            #[cfg(feature = "epr")]
            TimerType::PSSourceOffEpr => 1260,
            TimerType::PSSourceOnSpr => 435,
            TimerType::PSTransitionSpr => 500,
            #[cfg(feature = "epr")]
            TimerType::PSTransitionEpr => 925,
            TimerType::SenderResponse => usbpd_traits::SENDER_RESPONSE_MS,
            #[cfg(feature = "epr")]
            TimerType::SinkEPREnter => 500,
            #[cfg(feature = "epr")]
            TimerType::SinkEPRKeepAlive => 375,
            TimerType::SinkPPSPeriodic => 5000, // Max. 10 s
            // The automatic Wait retry must satisfy both tSinkRequest and tAMSRepeat.
            TimerType::SinkRequest => 100.max(AMS_REPEAT_MS),
            TimerType::SinkWaitCap => 465,
            TimerType::SourceCapability => 150,
            #[cfg(feature = "epr")]
            TimerType::SourceEPRKeepAlive => 875,
            TimerType::SourcePPSComm => 13500,
            TimerType::SinkTx => 18,
            TimerType::SwapSourceStart => 20,
            TimerType::VCONNDischarge => 200,
            TimerType::VCONNOn => 150,
            TimerType::VDMModeEntry => 45,
            TimerType::VDMModeExit => 45,
            TimerType::VDMResponse => usbpd_traits::VDM_RESPONSE_MS,
        };
        TIMER::after_timer(timer_type, milliseconds)
    }
}
