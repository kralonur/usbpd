//! EPR protocol layer extensions.
//!
//! Transmission and reception of EPR messages, per PD 3.3 sections 6.4.8, 6.5.18 and 6.5.19.
//! Implemented as `impl` blocks on the protocol layer types to keep the shared
//! files free of EPR logic.

use embassy_futures::select::{Either, select};
use usbpd_traits::Driver;

use super::message::data::request::EprRequestDataObject;
use super::message::data::sink_capabilities::SinkCapabilities;
use super::message::data::source_capabilities::{Augmented, PowerDataObject, SourceCapabilities};
use super::message::data::{Data, epr_mode};
use super::message::extended::extended_control::ExtendedControlMessageType;
use super::message::header::{DataMessageType, ExtendedMessageType, Header, MessageType};
use super::message::{Message, Payload, extended};
use super::{
    CHUNK_DATA_SIZE, EPR_CAPABILITIES_OBJECTS, EXT_HEADER_SIZE, MSG_HEADER_SIZE, ProtocolError, ProtocolLayer, RxError,
    SourceProtocolLayer, TxError,
};
use crate::PowerRole;
use crate::timers::{Timer, TimerType};

impl<DRIVER: Driver, TIMER: Timer> ProtocolLayer<DRIVER, TIMER> {
    /// Request EPR source capabilities (EPR_Get_SourceCap extended control message).
    pub fn transmit_epr_source_cap_request(&mut self) -> impl Future<Output = Result<(), ProtocolError>> {
        self.transmit_extended_control_message(ExtendedControlMessageType::EprGetSourceCap)
    }

    /// Transmit the device's EPR Source Capabilities
    ///
    /// Could be sent from a Source or Dual Role Device. Also accessible on
    /// [`SourceProtocolLayer`] via deref.
    pub async fn transmit_epr_source_capabilities(
        &mut self,
        source_capabilities: &SourceCapabilities,
    ) -> Result<(), ProtocolError> {
        debug_assert!(matches!(self.default_header.port_power_role(), PowerRole::Source));

        let pdos: heapless::Vec<_, 16> = source_capabilities.0.iter().cloned().collect();
        let extended_payload = extended::Extended::EprSourceCapabilities(pdos);

        let header = Header::new_extended(
            self.default_header,
            self.counters.tx_message,
            ExtendedMessageType::EprSourceCapabilities,
            0, // num_objects is 0 for extended messages
        );

        let mut message = Message::new(header);
        message.payload = Some(Payload::Extended(extended_payload));

        self.transmit(message).await
    }

    /// Transmit an EPR mode data message.
    pub fn transmit_epr_mode(
        &mut self,
        action: epr_mode::Action,
        data: u8,
    ) -> impl Future<Output = Result<(), ProtocolError>> {
        let header = Header::new_data(
            self.default_header,
            self.counters.tx_message,
            DataMessageType::EprMode,
            1,
        );

        let mdo = epr_mode::EprModeDataObject::default()
            .with_action(action)
            .with_data(data);

        self.transmit(Message::new_with_data(header, Data::EprMode(mdo)))
    }

    /// Transmit EPR sink capabilities in response to EPR_Get_Sink_Cap.
    ///
    /// Per PD 3.3 Sec. 9.2.4.10, sinks respond to EPR_Get_Sink_Cap
    /// messages with an EPR_Sink_Capabilities message.
    pub async fn transmit_epr_sink_capabilities(
        &mut self,
        capabilities: SinkCapabilities,
    ) -> Result<(), ProtocolError> {
        let mut block = [0; EPR_CAPABILITIES_OBJECTS * core::mem::size_of::<u32>()];
        let size = capabilities.for_transmission().to_bytes(&mut block);
        if size == 0 {
            return Err(ProtocolError::UnexpectedMessage);
        }
        for (chunk, carried) in block[..size].chunks(CHUNK_DATA_SIZE).enumerate() {
            if chunk > 0 {
                self.receive_epr_sink_chunk_request(chunk as u8).await?;
            }
            let objects = (EXT_HEADER_SIZE + carried.len()).div_ceil(core::mem::size_of::<u32>());
            let header = Header::new_extended(
                self.default_header,
                self.counters.tx_message,
                ExtendedMessageType::EprSinkCapabilities,
                objects as u8,
            );
            let extended = extended::ExtendedHeader::new(size as u16)
                .with_chunked(true)
                .with_chunk_number(chunk as u8);
            let mut bytes = [0; MSG_HEADER_SIZE + EXT_HEADER_SIZE + CHUNK_DATA_SIZE];
            header.to_bytes(&mut bytes);
            extended.to_bytes(&mut bytes[MSG_HEADER_SIZE..]);
            let start = MSG_HEADER_SIZE + EXT_HEADER_SIZE;
            bytes[start..start + carried.len()].copy_from_slice(carried);
            self.transmit_bytes(&bytes[..MSG_HEADER_SIZE + objects * core::mem::size_of::<u32>()])
                .await?;
        }
        Ok(())
    }

    /// Wait for and acknowledge the requested next Chunk, without feeding a
    /// Chunk Request into the received-data assembler (section 9.1.2.1.3.8).
    async fn receive_epr_sink_chunk_request(&mut self, chunk: u8) -> Result<(), ProtocolError> {
        let receive = async {
            loop {
                let mut bytes = [0; MSG_HEADER_SIZE + EXT_HEADER_SIZE + CHUNK_DATA_SIZE];
                let frame = self.receive_frame(&mut bytes).await?;
                let (header, extended, _) = Message::parse_extended_chunk(frame).map_err(RxError::from)?;
                if header.message_type() != MessageType::Extended(ExtendedMessageType::EprSinkCapabilities)
                    || !extended.chunked()
                    || !extended.request_chunk()
                    || extended.chunk_number() != chunk
                    || extended.data_size() != 0
                    || header.num_objects() != 1
                {
                    return Err(ProtocolError::UnexpectedMessage);
                }
                self.detect_revision(header)?;
                if !self.handle_rx_ack(&Message::new(header)).await? {
                    return Ok(());
                }
            }
        };
        match select(TimerType::get_timer::<TIMER>(TimerType::ChunkSenderRequest), receive).await {
            Either::First(_) => Err(RxError::ReceiveTimeout.into()),
            Either::Second(result) => result,
        }
    }
}

impl<DRIVER: Driver, TIMER: Timer> SourceProtocolLayer<DRIVER, TIMER> {
    /// Wait for the sink to request a capability with an EPR_Request Message
    pub async fn wait_for_epr_request(&mut self) -> Result<Message, ProtocolError> {
        // Only sources await a sink power request
        debug_assert!(matches!(self.default_header.port_power_role(), PowerRole::Source));

        self.receive_message_type(
            &[MessageType::Data(DataMessageType::EprRequest)],
            TimerType::SenderResponse,
        )
        .await
    }
}

/// Validate an outgoing EPR request.
///
/// Checks the raw RDO for spec compliance:
/// - unchunked extended messages bit must not be set,
/// - for an AVS RDO (requested PDO is an EPR AVS APDO, per PD 3.3 Table 6.22), the voltage
///   LSB two bits must be zero.
pub(super) fn validate_epr_request(epr: &EprRequestDataObject) -> Result<(), TxError> {
    let rdo_bits = epr.rdo;
    let unchunked = (rdo_bits >> 23) & 1 == 1;
    if unchunked {
        return Err(TxError::UnchunkedExtendedMessagesNotSupported);
    }

    // The requested PDO identifies the RDO format. Only an AVS RDO carries an output voltage at bits 9..20.
    if matches!(epr.pdo, PowerDataObject::Augmented(Augmented::Epr(_))) {
        let voltage = (rdo_bits >> 9) & 0xFFF;
        if (voltage as u16) & 0x3 != 0 {
            return Err(TxError::AvsVoltageAlignmentInvalid);
        }
    }

    Ok(())
}
