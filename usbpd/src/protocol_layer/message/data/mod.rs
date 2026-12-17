//! Definitions and implementations of data messages.
//!
//! Per PD 3.2 Sec. 6.4.
use core::mem::size_of;

use byteorder::{ByteOrder, LittleEndian};
use heapless::Vec;

use crate::protocol_layer::message::Payload;
use crate::protocol_layer::message::header::DataMessageType;

/// Size of a Power Data Object in bytes.
const PDO_SIZE: usize = size_of::<u32>();

pub mod source_capabilities;

pub mod sink_capabilities;

#[cfg(feature = "epr")]
pub mod epr_mode;

// FIXME: add documentation
#[allow(missing_docs)]
pub mod vendor_defined;

// FIXME: add documentation
#[allow(missing_docs)]
pub mod request;

/// Determine the kind of PDO.
pub trait PdoKind {
    /// Determine the kind of PDO at a given object position.
    fn at_object_position(&self, position: u8) -> Option<source_capabilities::Kind>;
}

impl PdoKind for () {
    fn at_object_position(&self, _position: u8) -> Option<source_capabilities::Kind> {
        None
    }
}

/// Data message payload types, per PD 3.2 Sec. 6.4.
#[derive(Debug, Clone)]
#[non_exhaustive]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[allow(unused)]
// TODO: Add missing types per PD 3.2 Sec. 6.4 and Tab. 6.6.
pub enum Data {
    /// Source capabilities.
    SourceCapabilities(source_capabilities::SourceCapabilities),
    /// Sink capabilities.
    SinkCapabilities(sink_capabilities::SinkCapabilities),
    /// Request for a power level from the source.
    Request(request::PowerSource),
    /// Used to enter, acknowledge or exit EPR mode.
    #[cfg(feature = "epr")]
    EprMode(epr_mode::EprModeDataObject),
    /// Vendor defined messages (VDM), per PD 3.2 Sec. 6.4.9.
    VendorDefined((vendor_defined::VdmHeader, Vec<u32, 7>)),
    /// Alert Data Object (ADO), Table 6.25. Additional objects are ignored.
    Alert(u32),
    /// Revision Message Data Object (RMDO), Table 6.31.
    Revision(u32),
    /// Source_Info: SIDO1 and, from R3.2 V1.2, SIDO2 (Tables 6.29, 6.30).
    /// Further objects are ignored.
    SourceInfo(Vec<u32, 2>),
    /// BIST Data Object (BDO), Table 6.23. Test data objects are ignored.
    Bist(u32),
    /// Battery Status Data Object (BSDO), Table 6.24.
    BatteryStatus(u32),
    /// Unknown data type.
    Unknown,
}

impl Data {
    /// Parse a data message.
    pub fn parse_message<P: PdoKind>(
        mut message: super::Message,
        message_type: DataMessageType,
        payload: &[u8],
        state: &P,
    ) -> Result<super::Message, super::ParseError> {
        let len = payload.len();
        message.payload = Some(Payload::Data(match message_type {
            DataMessageType::SourceCapabilities => Data::SourceCapabilities(source_capabilities::SourceCapabilities(
                payload
                    .as_chunks::<PDO_SIZE>()
                    .0
                    .iter()
                    .take(message.header.num_objects())
                    .map(|buf| source_capabilities::parse_raw_pdo(u32::from_le_bytes(*buf)))
                    .collect(),
            )),
            DataMessageType::SinkCapabilities if len > 0 && len == message.header.num_objects() * PDO_SIZE => {
                Data::SinkCapabilities(sink_capabilities::SinkCapabilities::new(
                    payload
                        .as_chunks::<PDO_SIZE>()
                        .0
                        .iter()
                        .take(message.header.num_objects())
                        .map(|buf| sink_capabilities::parse_raw_pdo(u32::from_le_bytes(*buf)))
                        .collect(),
                ))
            }
            DataMessageType::Request => {
                if len != 4 {
                    Data::Unknown
                } else {
                    let raw = request::RawDataObject(LittleEndian::read_u32(payload));
                    if let Some(t) = state.at_object_position(raw.object_position()) {
                        Data::Request(match t {
                            source_capabilities::Kind::FixedSupply | source_capabilities::Kind::VariableSupply => {
                                request::PowerSource::FixedVariableSupply(request::FixedVariableSupply(raw.0))
                            }
                            source_capabilities::Kind::Battery => {
                                request::PowerSource::Battery(request::Battery(raw.0))
                            }
                            source_capabilities::Kind::Pps => request::PowerSource::Pps(request::Pps(raw.0)),
                            source_capabilities::Kind::Avs => request::PowerSource::Avs(request::Avs(raw.0)),
                        })
                    } else {
                        Data::Request(request::PowerSource::Unknown(raw))
                    }
                }
            }
            #[cfg(feature = "epr")]
            DataMessageType::EprRequest => {
                let num_objects = message.header.num_objects();
                trace!("EprRequest: num_objects={}, len={}", num_objects, len);
                // Per PD 3.2 Sec. 6.4.9, EPR_Request always has 2 data objects
                if num_objects == 2 && len >= 2 * PDO_SIZE {
                    let rdo = LittleEndian::read_u32(&payload[..PDO_SIZE]);
                    let raw_pdo = LittleEndian::read_u32(&payload[PDO_SIZE..2 * PDO_SIZE]);
                    trace!("EprRequest: rdo=0x{:08X}, pdo=0x{:08X}", rdo, raw_pdo);

                    // Parse the PDO (second object) using the standard PDO parser
                    let pdo = source_capabilities::parse_raw_pdo(raw_pdo);

                    Data::Request(request::PowerSource::EprRequest(request::EprRequestDataObject {
                        rdo,
                        pdo,
                    }))
                } else {
                    warn!("Invalid EPR_Request: expected 2 data objects, got {}", num_objects);
                    Data::Unknown
                }
            }
            #[cfg(feature = "epr")]
            DataMessageType::EprMode => {
                if len != PDO_SIZE {
                    Data::Unknown
                } else {
                    Data::EprMode(epr_mode::EprModeDataObject(LittleEndian::read_u32(payload)))
                }
            }
            DataMessageType::Alert if len >= PDO_SIZE => Data::Alert(LittleEndian::read_u32(payload)),
            DataMessageType::BatteryStatus if len >= PDO_SIZE => Data::BatteryStatus(LittleEndian::read_u32(payload)),
            DataMessageType::Revision if len >= PDO_SIZE => Data::Revision(LittleEndian::read_u32(payload)),
            DataMessageType::SourceInfo if len >= PDO_SIZE => Data::SourceInfo(
                payload
                    .as_chunks::<PDO_SIZE>()
                    .0
                    .iter()
                    .take(message.header.num_objects().min(2))
                    .map(|buf| u32::from_le_bytes(*buf))
                    .collect(),
            ),
            DataMessageType::Bist if len >= PDO_SIZE => Data::Bist(LittleEndian::read_u32(payload)),
            DataMessageType::VendorDefined => {
                if len < PDO_SIZE {
                    Data::Unknown
                } else {
                    let header = vendor_defined::VdmHeader::from(LittleEndian::read_u32(payload));

                    let data = payload[PDO_SIZE..]
                        .as_chunks::<PDO_SIZE>()
                        .0
                        .iter()
                        .take(7)
                        .map(|buf| u32::from_le_bytes(*buf))
                        .collect::<Vec<u32, 7>>();

                    trace!("VDM RX: {:?} {:?}", header, data);

                    Data::VendorDefined((header, data))
                }
            }
            _ => {
                warn!("Unhandled message type");
                Data::Unknown
            }
        }));

        Ok(message)
    }

    /// Serialize message data to a slice, returning the number of written bytes.
    pub fn to_bytes(&self, payload: &mut [u8]) -> usize {
        match self {
            Self::Unknown => 0,
            Self::SourceCapabilities(caps) => caps.to_bytes(payload),
            Self::SinkCapabilities(caps) => caps.to_bytes(payload),
            Self::Request(request::PowerSource::FixedVariableSupply(data_object)) => data_object.to_bytes(payload),
            Self::Request(request::PowerSource::Pps(data_object)) => data_object.to_bytes(payload),
            Self::Request(request::PowerSource::Avs(data_object)) => data_object.to_bytes(payload),
            #[cfg(feature = "epr")]
            Self::Request(request::PowerSource::EprRequest(epr)) => request::epr::to_bytes(epr, payload),
            Self::Request(_) => unimplemented!(),
            #[cfg(feature = "epr")]
            Self::EprMode(epr_mode::EprModeDataObject(data_object)) => {
                LittleEndian::write_u32(payload, *data_object);
                PDO_SIZE
            }
            Self::Alert(data_object)
            | Self::Revision(data_object)
            | Self::Bist(data_object)
            | Self::BatteryStatus(data_object) => {
                LittleEndian::write_u32(payload, *data_object);
                PDO_SIZE
            }
            Self::SourceInfo(objects) => {
                for (chunk, object) in payload.as_chunks_mut::<PDO_SIZE>().0.iter_mut().zip(objects) {
                    *chunk = object.to_le_bytes();
                }
                objects.len() * PDO_SIZE
            }
            Self::VendorDefined((header, objects)) => {
                header.to_bytes(payload);
                for (chunk, object) in payload[PDO_SIZE..]
                    .as_chunks_mut::<PDO_SIZE>()
                    .0
                    .iter_mut()
                    .zip(objects)
                {
                    chunk.copy_from_slice(&object.to_le_bytes());
                }
                PDO_SIZE * (1 + objects.len())
            }
        }
    }
}
