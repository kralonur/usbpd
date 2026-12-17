//! EPR entry handshake under a single deadline.
use embassy_futures::select::{Either, select};

use super::*;

impl<DRIVER: Driver, TIMER: Timer, DPM: SinkDpm> Sink<DRIVER, TIMER, DPM> {
    pub(super) async fn enter_epr(
        &mut self,
        established: PowerSource,
        operational_pdp: units::Power,
    ) -> Result<State, Error> {
        // Request entry into EPR mode.
        // Per spec 9.2.27.2.1 (PE_SNK_Send_EPR_Mode_Entry), sink sends EPR_Mode (Enter)
        // and starts SenderResponseTimer and SinkEPREnterTimer.
        //
        // Per spec 6.4.9, the Data field shall be set to the EPR Sink Operational PDP.
        //
        let pdp_watts = (operational_pdp.value / units::MICROWATTS_PER_WATT) as u8;
        self.protocol_layer.transmit_epr_mode(Action::Enter, pdp_watts).await?;

        // Section 7.31.18.1: one continuous timer, anchored at Enter's
        // GoodCRC, spans both Ack and Succeeded.
        let exchange = async {
            let ack = self
                .protocol_layer
                .receive_message_type(
                    &[
                        MessageType::Data(DataMessageType::EprMode),
                        MessageType::Control(ControlMessageType::NotSupported),
                    ],
                    TimerType::SenderResponse,
                )
                .await?;
            if ack.header.message_type() == MessageType::Control(ControlMessageType::NotSupported) {
                return Ok(None);
            }
            let Some(Payload::Data(Data::EprMode(ack))) = ack.payload else {
                return Err(ProtocolError::UnexpectedMessage);
            };
            if ack.action() != Action::EnterAcknowledged {
                return if ack.action() == Action::EnterFailed {
                    Ok(Some(ack))
                } else {
                    Err(ProtocolError::UnexpectedMessage)
                };
            }
            let succeeded = self
                .protocol_layer
                .receive_message_type(&[MessageType::Data(DataMessageType::EprMode)], TimerType::SinkEPREnter)
                .await?;
            match succeeded.payload {
                Some(Payload::Data(Data::EprMode(mode))) => Ok(Some(mode)),
                _ => Err(ProtocolError::UnexpectedMessage),
            }
        };
        let state = match select(TimerType::get_timer::<TIMER>(TimerType::SinkEPREnter), exchange).await {
            // PD 3.3 §9.2.27.2.1: only before Enter Acknowledge.
            Either::Second(Ok(None)) => {
                self.device_policy_manager.epr_mode_entry_not_supported().await;
                State::Ready(established, false)
            }
            Either::Second(Ok(Some(mode))) if mode.action() == Action::EnterSucceeded => {
                self.mode = Mode::Epr;
                self.device_policy_manager.epr_mode_changed(true).await;
                State::EprWaitForCapabilities
            }
            Either::Second(Ok(Some(mode))) if mode.action() == Action::EnterFailed => {
                self.device_policy_manager
                    .epr_mode_entry_failed(epr_mode::DataEnterFailed::from(mode.data()))
                    .await;
                State::SendSoftReset
            }
            Either::Second(Err(error))
                if !matches!(
                    error,
                    ProtocolError::UnexpectedMessage | ProtocolError::RxError(RxError::ReceiveTimeout)
                ) =>
            {
                return Err(error.into());
            }
            _ => {
                self.device_policy_manager.epr_mode_entry_aborted(false).await;
                State::SendSoftReset
            }
        };
        Ok(state)
    }
}
