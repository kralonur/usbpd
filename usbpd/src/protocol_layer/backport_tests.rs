//! Regression tests for backported protocol fixes.

use super::*;
use crate::dummy::{DUMMY_CAPABILITIES, DummyDriver, DummyTimer, MAX_DATA_MESSAGE_SIZE};

#[test]
fn truncated_headers_return_length_errors() {
    // PD3 extended Status header, including the two-byte Extended Header.
    let status = [0xa2, 0x81, 0, 0];
    for len in 0..status.len() {
        std::assert!(matches!(
            Message::from_bytes(&status[..len]),
            Err(ParseError::InvalidLength { .. })
        ));
    }
}

#[cfg(feature = "epr")]
#[test]
fn invalid_epr_capability_lists_are_never_partially_decoded() {
    // Partial PDO, one past the PD limit, and one past the Vec capacity.
    for payload in [&[0; 5][..], &[0; 12 * 4][..], &[0; 17 * 4][..]] {
        std::assert!(matches!(
            Message::parse_extended_payload(ExtendedMessageType::EprSourceCapabilities, payload),
            Extended::Unknown
        ));
    }
}

#[cfg(feature = "epr")]
#[tokio::test]
async fn orphan_epr_continuation_is_not_a_complete_message() {
    let mut protocol = protocol();
    // A final chunk with no preceding chunk 0 must not be parsed as a new offer.
    let mut frame = crate::dummy::DUMMY_EPR_SOURCE_CAPS_CHUNK_1;
    frame[2] = (frame.len() - MSG_HEADER_SIZE - EXT_HEADER_SIZE) as u8;
    protocol.driver.inject_received_data(&frame);
    std::assert!(matches!(
        protocol.receive_message().await,
        Err(ProtocolError::RxError(RxError::UnsupportedMessage))
    ));
}

#[cfg(feature = "epr")]
#[tokio::test]
async fn epr_sink_capabilities_handoff_preserves_all_eleven_objects() {
    use message::data::sink_capabilities::{FixedSupply, SinkCapabilities, SinkPowerDataObject};

    let mut protocol = protocol();
    let mut capabilities = SinkCapabilities::new_vsafe5v_only(10);
    for voltage in [120, 140, 180, 240, 300, 400, 560, 640, 720, 960] {
        capabilities
            .0
            .push(SinkPowerDataObject::FixedSupply(FixedSupply::new(voltage, 10)))
            .unwrap();
    }
    let mut expected = [0; 44];
    std::assert_eq!(capabilities.to_bytes(&mut expected), expected.len());

    protocol.driver.inject_received_data(&[0xa1, 0x01]); // GoodCRC for chunk 0
    protocol.driver.inject_received_data(&[0xb2, 0x91, 0, 0x8c, 0, 0]); // Request chunk 1
    protocol.driver.inject_received_data(&[0xa1, 0x03]); // GoodCRC for chunk 1
    protocol.transmit_epr_sink_capabilities(capabilities).await.unwrap();

    let first = protocol.driver.probe_transmitted_data();
    let ack = protocol.driver.probe_transmitted_data();
    let last = protocol.driver.probe_transmitted_data();
    std::assert_eq!(&first[..4], &[0x92, 0xf0, 44, 0x80]);
    std::assert_eq!(&first[4..], &expected[..26]);
    std::assert_eq!(&ack[..], &[0x81, 0]);
    std::assert_eq!(&last[..4], &[0x92, 0xd2, 44, 0x88]);
    std::assert_eq!(&last[4..], &expected[26..]);
    std::assert_eq!(protocol.counters.tx_message.value(), 2);
}

fn protocol() -> ProtocolLayer<DummyDriver<MAX_DATA_MESSAGE_SIZE>, DummyTimer> {
    ProtocolLayer::new(
        DummyDriver::new(),
        Header::new_template(crate::DataRole::Ufp, PowerRole::Sink, SpecificationRevision::R3_X),
    )
}

#[tokio::test]
async fn malformed_frames_are_dropped_while_waiting_for_a_response() {
    let mut protocol = protocol();
    // Invalid specification revision, then an Accept from the source.
    protocol.driver.inject_received_data(&[0xe3, 0x01]);
    protocol.driver.inject_received_data(&[0xa3, 0x01]);
    let message = protocol
        .receive_message_type(
            &[MessageType::Control(ControlMessageType::Accept)],
            TimerType::SenderResponse,
        )
        .await
        .unwrap();
    std::assert_eq!(
        message.header.message_type(),
        MessageType::Control(ControlMessageType::Accept)
    );
}

#[tokio::test]
async fn truncated_extended_frame_does_not_panic() {
    let mut protocol = protocol();
    protocol.driver.inject_received_data(&[0xa2, 0x81]);
    protocol.driver.inject_received_data(&[0xa3, 0x01]);
    protocol
        .receive_message_type(
            &[MessageType::Control(ControlMessageType::Accept)],
            TimerType::SenderResponse,
        )
        .await
        .unwrap();
}

#[tokio::test]
async fn layer_resets_clear_receive_and_chunk_state() {
    for hard in [false, true] {
        let mut protocol = protocol();
        protocol.counters.rx_message = Some(Counter::new_from_value(CounterType::MessageId, 4));
        protocol.counters.tx_message.set(3);
        protocol.counters.retry.set(1);
        protocol.extended_rx_buffer.extend_from_slice(&[1, 2]).unwrap();
        protocol.extended_rx_expected = Some((ExtendedMessageType::Status, 40, 1));
        protocol.revision_locked = true;
        protocol.pending_rx.push(Message::new(*protocol.header()));
        if hard {
            protocol.hard_reset().await.unwrap();
        } else {
            protocol.reset();
        }
        std::assert!(protocol.counters.rx_message.is_none());
        std::assert_eq!(protocol.counters.tx_message.value(), 0);
        std::assert_eq!(protocol.counters.retry.value(), 0);
        std::assert!(protocol.extended_rx_buffer.is_empty());
        std::assert!(protocol.extended_rx_expected.is_none());
        std::assert!(protocol.pending_rx.queue.is_empty());
        std::assert_eq!(protocol.revision_locked, !hard);
    }
}

#[tokio::test]
async fn soft_reset_is_acknowledged_without_renegotiating_a_locked_revision() {
    let mut protocol = protocol();
    protocol.default_header.set_spec_revision(SpecificationRevision::R2_0);
    protocol.revision_locked = true;
    protocol.counters.rx_message = Some(Counter::new_from_value(CounterType::MessageId, 0));
    protocol.driver.inject_received_data(&[0xad, 0x01]);
    std::assert!(matches!(
        protocol.receive_message().await,
        Err(ProtocolError::RxError(RxError::SoftReset))
    ));
    let ack = Message::from_bytes(&protocol.driver.probe_transmitted_data()).unwrap();
    std::assert_eq!(
        ack.header.message_type(),
        MessageType::Control(ControlMessageType::GoodCRC)
    );
    std::assert!(matches!(ack.header.spec_revision(), Ok(SpecificationRevision::R3_X)));
    std::assert!(matches!(
        protocol.header().spec_revision(),
        Ok(SpecificationRevision::R2_0)
    ));
}

#[tokio::test]
async fn software_retry_exhaustion_advances_message_id() {
    let mut protocol = protocol();
    // Wrong GoodCRC IDs must retry, not escape as an acknowledgement error.
    for _ in 0..3 {
        protocol.driver.inject_received_data(&[0x81, 0x02]);
    }
    std::assert!(matches!(
        protocol
            .transmit_control_message(ControlMessageType::GetSourceCap)
            .await,
        Err(ProtocolError::TransmitRetriesExceeded(2))
    ));
    std::assert_eq!(protocol.counters.tx_message.value(), 1);
    for _ in 0..3 {
        let message = Message::from_bytes(&protocol.driver.probe_transmitted_data()).unwrap();
        std::assert_eq!(message.header.message_id(), 0);
    }
}

#[cfg(feature = "epr")]
#[test]
fn avs_alignment_validation_uses_the_requested_pdo() {
    use message::data::source_capabilities::{Augmented, EprAdjustableVoltageSupply, FixedSupply, PowerDataObject};
    let protocol = protocol();
    let header = Header::new_data(
        *protocol.header(),
        protocol.counters.tx_message,
        DataMessageType::EprRequest,
        2,
    );
    // Object 8 is AVS; object-position bits are not an APDO type discriminator.
    let request = request::EprRequestDataObject {
        rdo: 0x8000_0200,
        pdo: PowerDataObject::Augmented(Augmented::Epr(EprAdjustableVoltageSupply(0xd000_0000))),
    };
    let message = Message::new_with_data(header, Data::Request(request::PowerSource::EprRequest(request)));
    std::assert!(matches!(
        ProtocolLayer::<DummyDriver<MAX_DATA_MESSAGE_SIZE>, DummyTimer>::validate_outgoing_message(&message),
        Err(TxError::AvsVoltageAlignmentInvalid)
    ));
    // Object 3 is fixed; its position must not cause AVS validation.
    let request = request::EprRequestDataObject {
        rdo: 0x3000_0200,
        pdo: PowerDataObject::FixedSupply(FixedSupply(0)),
    };
    let message = Message::new_with_data(header, Data::Request(request::PowerSource::EprRequest(request)));
    std::assert!(
        ProtocolLayer::<DummyDriver<MAX_DATA_MESSAGE_SIZE>, DummyTimer>::validate_outgoing_message(&message).is_ok()
    );
}

struct HardwareDriver(DriverTxError);
impl Driver for HardwareDriver {
    const HAS_AUTO_GOOD_CRC: bool = true;
    const HAS_AUTO_RETRY: bool = true;
    async fn wait_for_vbus(&mut self) {}
    async fn receive(&mut self, _: &mut [u8]) -> Result<usize, DriverRxError> {
        core::future::pending().await
    }
    async fn transmit(&mut self, _: &[u8]) -> Result<(), DriverTxError> {
        Err(self.0)
    }
    async fn transmit_hard_reset(&mut self) -> Result<(), DriverTxError> {
        Ok(())
    }
}

#[tokio::test]
async fn hardware_retry_exhaustion_advances_id_but_deferral_does_not() {
    for (error, expected) in [
        (DriverTxError::Discarded, 1),
        (DriverTxError::NotAcknowledged, 1),
        (DriverTxError::Deferred, 0),
    ] {
        let mut protocol = ProtocolLayer::<_, DummyTimer>::new(HardwareDriver(error), *protocol().header());
        let result = protocol
            .transmit_control_message(ControlMessageType::GetSourceCap)
            .await;
        std::assert!(if expected == 0 {
            matches!(result, Err(ProtocolError::TransmitDeferred))
        } else {
            matches!(result, Err(ProtocolError::TransmitRetriesExceeded(2)))
        });
        std::assert_eq!(protocol.counters.tx_message.value(), expected);
    }
}

#[tokio::test]
async fn partner_message_during_goodcrc_wait_is_acknowledged_and_delivered_once() {
    let mut protocol = protocol();
    protocol.default_header.set_spec_revision(SpecificationRevision::R2_0);
    protocol.revision_locked = true;
    protocol.driver.inject_received_data(&DUMMY_CAPABILITIES);
    protocol.driver.inject_received_data(&DUMMY_CAPABILITIES);
    protocol.driver.inject_received_data(&[0x81, 0]);
    protocol
        .transmit_control_message(ControlMessageType::GetSourceCap)
        .await
        .unwrap();
    for kind in [
        ControlMessageType::GetSourceCap,
        ControlMessageType::GoodCRC,
        ControlMessageType::GoodCRC,
    ] {
        let message = Message::from_bytes(&protocol.driver.probe_transmitted_data()).unwrap();
        std::assert_eq!(message.header.message_type(), MessageType::Control(kind));
    }
    let message = protocol.receive_message().await.unwrap();
    std::assert!(matches!(
        message.payload,
        Some(Payload::Data(Data::SourceCapabilities(_)))
    ));
    std::assert!(matches!(
        protocol.header().spec_revision(),
        Ok(SpecificationRevision::R2_0)
    ));
    std::assert!(matches!(
        protocol
            .receive_message_type(
                &[MessageType::Data(DataMessageType::SourceCapabilities)],
                TimerType::SenderResponse,
            )
            .await,
        Err(ProtocolError::RxError(RxError::ReceiveTimeout))
    ));
}
