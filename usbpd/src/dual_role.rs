//! Implementation of a dual role device

use core::marker::PhantomData;

use usbpd_traits::Driver;

use crate::PowerRole;
use crate::sink::device_policy_manager::SinkDpm;
use crate::sink::policy_engine::{Error as SinkError, Sink};
use crate::source::device_policy_manager::SourceDpm;
use crate::source::policy_engine::{Error as SourceError, Source};
use crate::timers::Timer;

/// Errors that can occur in the either the sink or source policy engine state machine.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Error while operating as a Sink
    Sink(SinkError),
    /// Error while operating as a Source
    Source(SourceError),
}

/// Dual Role Port that will automatically undergo role swaps,
/// using the defined functions in the two `DualRoleDevicePolicyManagers`
#[derive(Debug)]
pub struct DualRolePort<DRIVER, TIMER, DPM>
where
    DRIVER: Driver,
    TIMER: Timer,
    DPM: SourceDpm + SinkDpm,
{
    device_policy_manager: DPM,
    driver: DRIVER,
    timer: PhantomData<TIMER>,
}

impl<DRIVER, TIMER, DPM> DualRolePort<DRIVER, TIMER, DPM>
where
    DRIVER: Driver,
    TIMER: Timer,
    DPM: SourceDpm + SinkDpm,
{
    /// Create a new dual role policy engine with a given `driver`.
    pub fn new(driver: DRIVER, device_policy_manager: DPM) -> Self {
        Self {
            device_policy_manager,
            driver,
            timer: PhantomData,
        }
    }

    /// Run until a policy engine encounters an unrecoverable error.
    pub async fn run(self, initial_role: PowerRole) -> Result<(), Error> {
        let mut driver = self.driver;
        let mut dpm = self.device_policy_manager;
        let mut role = initial_role;
        // A PR_Swap or FR_Swap never changes the data role, revision or VCONN ownership.
        let mut handover = None;

        loop {
            match role {
                PowerRole::Source => {
                    let mut source = Source::<DRIVER, TIMER, DPM>::new_dual_role(driver, dpm, handover.is_some());
                    if let Some((header, vconn_source)) = handover {
                        source.protocol_layer.resume_after_swap(header);
                        source.vconn_source = vconn_source;
                    }
                    source.run().await.map_err(Error::Source)?;
                    handover = Some((*source.protocol_layer.header(), source.vconn_source));
                    (driver, dpm) = source.deconstruct();
                    role = PowerRole::Sink;
                }
                PowerRole::Sink => {
                    let mut sink = Sink::<DRIVER, TIMER, DPM>::new_dual_role(driver, dpm);
                    if let Some((header, vconn_source)) = handover {
                        sink.protocol_layer.resume_after_swap(header);
                        sink.vconn_source = vconn_source;
                    }
                    sink.run().await.map_err(Error::Sink)?;
                    handover = Some((*sink.protocol_layer.header(), sink.vconn_source));
                    (driver, dpm) = sink.deconstruct();
                    role = PowerRole::Source;
                }
            }
        }
    }
}
