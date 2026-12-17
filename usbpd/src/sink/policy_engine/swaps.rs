//! Optional sink data, power and VCONN role swaps.
use super::*;
use crate::SwapType;

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Dual Role Port Swap States
pub(super) enum SwapState {
    Data(DataRoleSwap),
    Power(PowerRoleSwap),
    FastPower(FastPowerRoleSwap),
}

/// State during a Data Role Swap execution (for both directions)
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) enum DataRoleSwap {
    Evaluate,
    Accept,
    Change,
    Send,
    Reject,
}

/// State during a Power Role Swap execution
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) enum PowerRoleSwap {
    Evaluate,
    Accept,
    TransitionToOff,
    AssertRp,
    SourceOn,
    Send,
    Reject,
}

/// State during a Fast Power Role Swap execution
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) enum FastPowerRoleSwap {
    // TODO: Determine how to best poll & enter FrSwaps
    #[allow(unused)]
    Start,
    Send,
    TransitionToOff,
    VbusApplied,
    AssertRp,
    SourceOn,
}

/// PD 3.2 Sec. 8.3.3.20 Vconn Swap. State during a Vconn Swap execution
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) enum VcsState {
    SendSwap,
    AcceptSwap,
    WaitForVconn,
    TurnOffVconn,
    TurnOnVconn,
    SendPsRdy,
    // FIXME: For now, forcing a different state traversla, resulting in this being unused
    #[allow(unused)]
    ForceVconn,
}

impl<DRIVER: Driver, TIMER: Timer, DPM: SinkDpm> Sink<DRIVER, TIMER, DPM> {
    pub(super) fn resume_contract(&self) -> State {
        match self.established_request {
            Some(request) => State::Ready(request, false),
            None => State::ErrorRecovery,
        }
    }

    pub(super) async fn execute_data_role_swap_state(&mut self, state: DataRoleSwap) -> Result<State, Error> {
        match state {
            // PD 3.2 Sec. 8.3.3.19.2.1 (PE_DRS_DFP_UFP_Evaluate_Swap, PE_DRS_UFP_DFP_Evaluate_Swap):
            DataRoleSwap::Evaluate => Ok(State::DrpSwap(SwapState::Data(
                match self.device_policy_manager.evaluate_swap_request(SwapType::Data).await {
                    true => DataRoleSwap::Accept,
                    false => DataRoleSwap::Reject,
                },
            ))),
            // PD 3.2 Sec. 8.3.3.19.1.3 (PE_DRS_DFP_UFP_Accept_Swap, PE_DRS_UFP_DFP_Accept_Swap):
            DataRoleSwap::Accept => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;
                Ok(State::DrpSwap(SwapState::Data(DataRoleSwap::Change)))
            }
            // PD 3.2 Sec. 8.3.3.19.1.4 (PE_DRS_DFP_UFP_Change_to_UFP_Swap, PE_DRS_UFP_DFP_Change_to_DFP_Swap):
            DataRoleSwap::Change => {
                let new_role = match self.protocol_layer.header().port_data_role() {
                    DataRole::Ufp => DataRole::Dfp,
                    DataRole::Dfp => DataRole::Ufp,
                };
                self.device_policy_manager.swap_data_role(new_role).await;
                self.protocol_layer.set_header_data_role(new_role);
                Ok(self.resume_contract())
            }
            // PD 3.2 Sec. 8.3.3.19.1.5 (PE_DRS_DFP_UFP_Send_Swap, PE_DRS_UFP_DFP_Send_Swap):
            DataRoleSwap::Send => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::DrSwap)
                    .await?;

                let message = self
                    .protocol_layer
                    .receive_message_type(
                        &[
                            MessageType::Control(ControlMessageType::Accept),
                            MessageType::Control(ControlMessageType::Reject),
                            MessageType::Control(ControlMessageType::Wait),
                        ],
                        TimerType::SenderResponse,
                    )
                    .await?;

                match message.header.message_type() {
                    MessageType::Control(ControlMessageType::Accept) => {
                        Ok(State::DrpSwap(SwapState::Data(DataRoleSwap::Change)))
                    }

                    MessageType::Control(ControlMessageType::Reject) => Ok(self.resume_contract()),

                    // Per PD 3.2 Sec. 6.6.4.3: after a DR_Swap Wait, only a new DR_Swap is
                    // gated (tDRSwapWait); a power Request must not be armed, so no
                    // SinkRequestTimer. Re-initiating the DR_Swap is left to the DPM.
                    MessageType::Control(ControlMessageType::Wait) => Ok(self.resume_contract()),

                    _ => Err(Error::Protocol(ProtocolError::UnexpectedMessage)),
                }
            }
            // PD 3.2 Sec. 8.3.3.19.1.6 (PE_DRS_DFP_UFP_Reject_Swap, PE_DRS_UFP_DFP_Reject_Swap):
            DataRoleSwap::Reject => {
                // FIXME: Wait Message logic
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Reject)
                    .await?;
                Ok(self.resume_contract())
            }
        }
    }

    async fn wait_for_source_off(&mut self) -> Result<(), Error> {
        self.device_policy_manager.disable().await;
        let timer_type = match self.mode {
            Mode::Spr => TimerType::PSSourceOffSpr,
            #[cfg(feature = "epr")]
            Mode::Epr => TimerType::PSSourceOffEpr,
        };
        self.protocol_layer
            .receive_message_type(&[MessageType::Control(ControlMessageType::PsRdy)], timer_type)
            .await?;
        // PD 3.2 §6.2.1.1.4: GoodCRC for the initial Source's PS_RDY still
        // says Sink. All subsequent PE messages, including our PS_RDY, say Source.
        self.protocol_layer.set_header_power_role(PowerRole::Source);
        Ok(())
    }

    pub(super) async fn execute_power_role_swap_state(&mut self, state: PowerRoleSwap) -> Result<State, Error> {
        match state {
            // PD 3.2 Sec. 8.3.3.19.4.2 (PE_PRS_SNK_SRC_Evaluate_Swap):
            PowerRoleSwap::Evaluate => {
                if self.device_policy_manager.evaluate_swap_request(SwapType::Power).await {
                    Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::Accept)))
                } else {
                    Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::Reject)))
                }
            }
            // PD 3.2 Sec. 8.3.3.19.4.3 (PE_PRS_SNK_SRC_Accept_Swap):
            PowerRoleSwap::Accept => {
                DPM::set_fr_swap_detect(false).await;
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;
                Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::TransitionToOff)))
            }
            // PD 3.2 Sec. 8.3.3.19.4.4 (PE_PRS_SNK_SRC_Transition_to_off):
            PowerRoleSwap::TransitionToOff => {
                self.wait_for_source_off().await?;
                Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::AssertRp)))
            }
            // PD 3.2 Sec. 8.3.3.19.4.5 (PE_PRS_SNK_SRC_Assert_Rp):
            PowerRoleSwap::AssertRp => {
                self.device_policy_manager.cc_source().await;
                Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::SourceOn)))
            }
            // PD 3.2 Sec. 8.3.3.19.4.6 (PE_PRS_SNK_SRC_Source_on):
            PowerRoleSwap::SourceOn => {
                self.device_policy_manager.source_on().await;
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PsRdy)
                    .await?;
                Ok(State::PrSwapToSourceStartup)
            }
            // PD 3.2 Sec. 8.3.3.19.4.7 (PE_PRS_SNK_SRC_Send_Swap):
            PowerRoleSwap::Send => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PrSwap)
                    .await?;

                let message = self
                    .protocol_layer
                    .receive_message_type(
                        &[
                            MessageType::Control(ControlMessageType::Accept),
                            MessageType::Control(ControlMessageType::Reject),
                            MessageType::Control(ControlMessageType::Wait),
                        ],
                        TimerType::SenderResponse,
                    )
                    .await?;

                match message.header.message_type() {
                    MessageType::Control(ControlMessageType::Accept) => {
                        Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::TransitionToOff)))
                    }

                    MessageType::Control(ControlMessageType::Reject)
                    | MessageType::Control(ControlMessageType::Wait) => Ok(self.resume_contract()),

                    _ => Err(Error::Protocol(ProtocolError::UnexpectedMessage)),
                }
            }
            // PD 3.2 Sec. 8.3.3.19.4.8 (PE_PRS_SNK_SRC_Reject_Swap):
            PowerRoleSwap::Reject => {
                // FIXME: Wait Message logic
                /*
                   There is also the option to exit this state with a Wait message if the DPM decides
                   that the swap request can be met in the future. Adding the ability for the DPM to
                   return Waits to these types of message would be a good feature to implement in the
                   future, but is not necessary.

                   For example, a workaround to this would be if the DPM wants to respond Wait, but can't,
                   the DPM can itself request a Swap once it can fulfill the requirements.
                */
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Reject)
                    .await?;
                Ok(self.resume_contract())
            }
        }
    }

    pub(super) async fn execute_fast_power_role_swap_state(
        &mut self,
        state: FastPowerRoleSwap,
    ) -> Result<State, Error> {
        match state {
            // PD 3.2 Sec. 8.3.3.19.6.1 (PE_FRS_SNK_SRC_Start_AMS):
            FastPowerRoleSwap::Start => Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::Send))),
            // PD 3.2 Sec. 8.3.3.19.6.2 (PE_FRS_SNK_SRC_Send_Swap):
            FastPowerRoleSwap::Send => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::FrSwap)
                    .await?;

                self.protocol_layer
                    .receive_message_type(
                        &[MessageType::Control(ControlMessageType::Accept)],
                        TimerType::SenderResponse,
                    )
                    .await?;

                Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::TransitionToOff)))
            }
            // PD 3.2 Sec. 8.3.3.19.6.3 (PE_FRS_SNK_SRC_Transition_to_off):
            FastPowerRoleSwap::TransitionToOff => {
                self.wait_for_source_off().await?;
                Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::VbusApplied)))
            }
            // PD 3.2 Sec. 8.3.3.19.6.4 (PE_FRS_SNK_SRC_Vbus_Applied):
            FastPowerRoleSwap::VbusApplied => {
                self.device_policy_manager.source_on().await;
                Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::AssertRp)))
            }
            // PD 3.2 Sec. 8.3.3.19.6.5 (PE_FRS_SNK_SRC_Assert_Rp):
            FastPowerRoleSwap::AssertRp => {
                self.device_policy_manager.cc_source().await;
                Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::SourceOn)))
            }
            // PD 3.2 Sec. 8.3.3.19.6.6 (PE_FRS_SNK_SRC_Source_on):
            FastPowerRoleSwap::SourceOn => {
                // FIXME: Determine if using .source_on() for `VbusApplied` is correct.
                // self.device_policy_manager.source_on().await;
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PsRdy)
                    .await?;
                Ok(State::PrSwapToSourceStartup)
            }
        }
    }

    // PD 3.2 Sec. 8.3.3.20 Sink Vconn Swap
    pub(super) async fn execute_vconn_swap_state(&mut self, state: VcsState) -> Result<State, Error> {
        let new_state = match state {
            // PD 3.2 Sec. 8.3.3.20.1 (PE_VCS_Send_Swap):
            VcsState::SendSwap => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::VconnSwap)
                    .await?;

                let message = self
                    .protocol_layer
                    .receive_message_type(
                        &[
                            MessageType::Control(ControlMessageType::Accept),
                            MessageType::Control(ControlMessageType::Reject),
                            MessageType::Control(ControlMessageType::Wait),
                            MessageType::Control(ControlMessageType::NotSupported),
                        ],
                        TimerType::SenderResponse,
                    )
                    .await?;

                match message.header.message_type() {
                    MessageType::Control(ControlMessageType::Accept) => match self.vconn_source {
                        true => State::VconnSwap(VcsState::WaitForVconn),
                        false => State::VconnSwap(VcsState::TurnOnVconn),
                    },
                    MessageType::Control(ControlMessageType::Reject) => self.resume_contract(),
                    MessageType::Control(ControlMessageType::Wait) => self.resume_contract(), // FIXME: inform DPM and change to `true`
                    // May also transition to ForceVconn if NotSupported message and port presently not vconn source
                    MessageType::Control(ControlMessageType::NotSupported) => {
                        if let Some(caps) = self.source_capabilities.as_ref() {
                            self.device_policy_manager
                                .inform(caps, Info::NotSupportedReceived)
                                .await;
                        }
                        self.resume_contract()
                    }
                    _ => Err(Error::Protocol(ProtocolError::UnexpectedMessage))?,
                }
            }
            // PD 3.2 Sec. 8.3.3.20.3 (PE_VCS_Accept_Swap):
            VcsState::AcceptSwap => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;

                if self.vconn_source {
                    State::VconnSwap(VcsState::WaitForVconn)
                } else {
                    State::VconnSwap(VcsState::TurnOnVconn)
                }
            }
            // PD 3.2 Sec. 8.3.3.20.5 (PE_VCS_Wait_for_Vconn):
            VcsState::WaitForVconn => {
                self.protocol_layer
                    .receive_message_type(&[MessageType::Control(ControlMessageType::PsRdy)], TimerType::VCONNOn)
                    .await?;

                State::VconnSwap(VcsState::TurnOffVconn)
            }
            // PD 3.2 Sec. 8.3.3.20.6 (PE_VCS_Turn_Off_Vconn):
            VcsState::TurnOffVconn => {
                self.device_policy_manager
                    .drive_vconn(false)
                    .await
                    .map_err(|_| Error::ReconnectionRequired)?;
                self.vconn_source = false;

                self.resume_contract()
            }
            // PD 3.2 Sec. 8.3.3.20.7 (PE_VCS_Turn_On_Vconn):
            VcsState::TurnOnVconn => {
                self.device_policy_manager
                    .drive_vconn(true)
                    .await
                    .map_err(|_| Error::ReconnectionRequired)?;
                self.vconn_source = true;
                State::VconnSwap(VcsState::SendPsRdy)
            }
            // PD 3.2 Sec. 8.3.3.20.8 (PE_VCS_Send_PS_Rdy):
            VcsState::SendPsRdy => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PsRdy)
                    .await?;
                self.resume_contract()
            }
            // PD 3.2 Sec. 8.3.3.20.9 (PE_VCS_Force_Vconn):
            VcsState::ForceVconn => {
                self.device_policy_manager
                    .drive_vconn(true)
                    .await
                    .map_err(|_| Error::ReconnectionRequired)?;
                self.resume_contract()
            }
        };

        Ok(new_state)
    }
}
