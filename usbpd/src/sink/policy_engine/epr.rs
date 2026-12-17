//! EPR entry handshake under a single deadline.
use embassy_futures::select::{Either, select};

use super::*;

impl<DRIVER: Driver, TIMER: Timer, DPM: SinkDpm> Sink<DRIVER, TIMER, DPM> {
    pub(super) async fn enter_epr(&mut self, operational_pdp: units::Power) -> Result<State, Error> {
        // Request entry into EPR mode.
        // Per spec 8.3.3.26.2.1 (PE_SNK_Send_EPR_Mode_Entry), sink sends EPR_Mode (Enter)
        // and starts SenderResponseTimer and SinkEPREnterTimer.
        //
        // Per spec 6.4.10, the Data field shall be set to the EPR Sink Operational PDP.
        //
        let pdp_watts = (operational_pdp.value / units::MICROWATTS_PER_WATT) as u8;
        self.protocol_layer.transmit_epr_mode(Action::Enter, pdp_watts).await?;

        // Section 6.6.21.1: one continuous timer, anchored at Enter's
        // GoodCRC, spans both Ack and Succeeded.
        let exchange = async {
            let ack = self
                .protocol_layer
                .receive_message_type(
                    &[MessageType::Data(DataMessageType::EprMode)],
                    TimerType::SenderResponse,
                )
                .await?;
            let Some(Payload::Data(Data::EprMode(ack))) = ack.payload else {
                return Err(ProtocolError::UnexpectedMessage);
            };
            if ack.action() != Action::EnterAcknowledged {
                return if ack.action() == Action::EnterFailed {
                    Ok(ack)
                } else {
                    Err(ProtocolError::UnexpectedMessage)
                };
            }
            let succeeded = self
                .protocol_layer
                .receive_message_type(&[MessageType::Data(DataMessageType::EprMode)], TimerType::SinkEPREnter)
                .await?;
            match succeeded.payload {
                Some(Payload::Data(Data::EprMode(mode))) => Ok(mode),
                _ => Err(ProtocolError::UnexpectedMessage),
            }
        };
        let state = match select(TimerType::get_timer::<TIMER>(TimerType::SinkEPREnter), exchange).await {
            Either::Second(Ok(mode)) if mode.action() == Action::EnterSucceeded => {
                self.mode = Mode::Epr;
                self.device_policy_manager.epr_mode_changed(true).await;
                State::EprWaitForCapabilities
            }
            Either::Second(Ok(mode)) if mode.action() == Action::EnterFailed => {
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
