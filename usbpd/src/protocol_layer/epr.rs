//! Extended Power Range mode and capability exchanges.

use super::*;
use crate::protocol_layer::message::data::epr_mode::EprModeDataObject;

impl<DRIVER: Driver, TIMER: Timer> ProtocolLayer<DRIVER, TIMER> {
    /// Transmit an EPR mode data message.
    pub async fn transmit_epr_mode(
        &mut self,
        action: message::data::epr_mode::Action,
        data: u8,
    ) -> Result<(), ProtocolError> {
        let header = Header::new_data(
            self.default_header,
            self.counters.tx_message,
            DataMessageType::EprMode,
            1,
        );

        let mdo = EprModeDataObject::default().with_action(action).with_data(data);

        self.transmit(Message::new_with_data(header, Data::EprMode(mdo))).await
    }

    /// Transmit EPR sink capabilities in response to EPR_Get_Sink_Cap.
    ///
    /// Per USB PD Spec R3.2 Section 8.3.3.3.10, sinks respond to EPR_Get_Sink_Cap
    /// messages with an EPR_Sink_Capabilities message.
    pub async fn transmit_epr_sink_capabilities(
        &mut self,
        capabilities: message::data::sink_capabilities::SinkCapabilities,
    ) -> Result<(), ProtocolError> {
        let mut block = [0; EPR_CAPABILITIES_OBJECTS * core::mem::size_of::<u32>()];
        let size = capabilities.to_bytes(&mut block);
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
            let extended = message::extended::ExtendedHeader::new(size as u16)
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
    /// Chunk Request into the received-data assembler (section 6.12.2.1.1).
    async fn receive_epr_sink_chunk_request(&mut self, chunk: u8) -> Result<(), ProtocolError> {
        let receive = async {
            loop {
                let mut bytes = [0; MSG_HEADER_SIZE + EXT_HEADER_SIZE + CHUNK_DATA_SIZE];
                let len = self.driver.receive(&mut bytes).await.map_err(|error| match error {
                    DriverRxError::HardReset => RxError::HardReset,
                    DriverRxError::Discarded => RxError::UnsupportedMessage,
                })?;
                let frame = bytes.get(..len).ok_or(RxError::UnsupportedMessage)?;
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

    /// Transmit the device's EPR Source Capabilities
    ///
    /// Could be sent from a Source or Dual Role Device
    pub async fn transmit_epr_source_capabilities(
        &mut self,
        source_capabilities: &SourceCapabilities,
    ) -> Result<(), ProtocolError> {
        debug_assert!(matches!(self.default_header.port_power_role(), PowerRole::Source));

        let pdos: heapless::Vec<_, 16> = source_capabilities.0.iter().cloned().collect();
        let extended_payload = message::extended::Extended::EprSourceCapabilities(pdos);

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
}

impl<DRIVER: Driver, TIMER: Timer> SourceProtocolLayer<DRIVER, TIMER> {
    /// Wait for the sink to request a capability with an EPR_Request Message
    pub async fn wait_for_epr_request(&mut self) -> Result<Message, ProtocolError> {
        // Only sources await a sink power request
        debug_assert!(matches!(self.default_header.port_power_role(), PowerRole::Source));

        self.receive_message_type(
            &[MessageType::Data(message::header::DataMessageType::EprRequest)],
            TimerType::SenderResponse,
        )
        .await
    }
}
