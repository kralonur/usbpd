//! EPR extended message payloads.
//!
//! Serialization of EPR source/sink capability lists, per PD 3.3 sections 6.5.18 and 6.5.19.

use byteorder::{ByteOrder, LittleEndian};
use heapless::Vec;

use crate::protocol_layer::message::data::sink_capabilities::SinkPowerDataObject;
use crate::protocol_layer::message::data::source_capabilities::PowerDataObject;

/// Serialize an EPR PDO list to a slice, returning the number of written bytes.
///
/// Used by both `EPR_Source_Capabilities` (SPR PDOs including AVS) and `EPR_Sink_Capabilities`.
pub(crate) fn serialize_pdos<PDO>(pdos: &[PDO], payload: &mut [u8]) -> usize
where
    PDO: PdoRaw,
{
    let mut written = 0;
    for pdo in pdos {
        LittleEndian::write_u32(&mut payload[written..written + 4], pdo.pdo_raw());
        written += 4;
    }
    written
}

/// A PDO that can be converted to its raw `u32` representation.
pub(crate) trait PdoRaw {
    fn pdo_raw(&self) -> u32;
}

impl PdoRaw for PowerDataObject {
    fn pdo_raw(&self) -> u32 {
        self.to_raw()
    }
}

impl PdoRaw for SinkPowerDataObject {
    fn pdo_raw(&self) -> u32 {
        self.to_raw()
    }
}

/// Parse a payload of 4-byte little-endian PDOs into a heapless `Vec`.
pub(crate) fn parse_pdos<Pdo, const N: usize>(payload: &[u8], decode: impl Fn(u32) -> Pdo) -> Option<Vec<Pdo, N>> {
    use crate::protocol_layer::message::data::sink_capabilities::MAX_CAPABILITIES_LEN;

    // PD 3.3 §6.5.18: one to eleven complete PDOs. Never truncate a partial
    // offer or collect unbounded input into a fixed-size Vec.
    let (objects, remainder) = payload.as_chunks::<4>();
    if !remainder.is_empty() || !(1..=MAX_CAPABILITIES_LEN.min(N)).contains(&objects.len()) {
        return None;
    }
    Some(objects.iter().map(|buf| decode(u32::from_le_bytes(*buf))).collect())
}

#[cfg(test)]
mod tests {
    use super::SinkPowerDataObject;
    use crate::protocol_layer::message::Message;
    use crate::protocol_layer::message::extended::Extended;
    use crate::protocol_layer::message::header::ExtendedMessageType;

    #[test]
    fn sink_capabilities_preserve_all_positions_and_apdo_types() {
        let kind = ExtendedMessageType::EprSinkCapabilities;
        let mut bytes = [0; 44];
        bytes[..4].copy_from_slice(&0x0001_900au32.to_le_bytes());
        bytes[4..8].copy_from_slice(&0xe004_b0e1u32.to_le_bytes());
        bytes[40..].copy_from_slice(&0xd3c0_968cu32.to_le_bytes());
        let message = Message::parse_extended_payload(kind, &bytes);
        let Extended::EprSinkCapabilities(pdos) = &message else {
            panic!("missing EPR sink capabilities")
        };
        assert_eq!(pdos.len(), 11);
        assert!(matches!(pdos[1], SinkPowerDataObject::SprAvs(_)));
        assert!(matches!(pdos[10], SinkPowerDataObject::EprAvs(_)));
        let mut encoded = [0; 44];
        assert_eq!(message.to_bytes(&mut encoded), bytes.len());
        assert_eq!(encoded, bytes);
        for malformed in [&bytes[..0], &bytes[..43], &[0; 48][..]] {
            assert!(matches!(
                Message::parse_extended_payload(kind, malformed),
                Extended::Unknown
            ));
        }
    }
}
