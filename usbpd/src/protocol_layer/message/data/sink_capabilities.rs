//! Definitions of sink capabilities data message content.
//!
//! Sink capabilities are sent in response to Get_Sink_Cap messages.
//! Per PD 3.3 Sec. 6.4.1.2, the Sink_Capabilities message
//! contains Power Data Objects describing what power levels the sink can operate at.
use heapless::Vec;
use proc_bitfield::bitfield;
use uom::si::electric_current::centiampere;

use crate::_50millivolts_mod::_50millivolts;
use crate::_250milliwatts_mod::_250milliwatts;
use crate::units::{ElectricCurrent, ElectricPotential, Power};

/// Fast Role Swap required USB Type-C current.
/// Per PD 3.3 Table 6.9.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FastRoleSwapCurrent {
    /// Fast Role Swap not supported (default)
    #[default]
    NotSupported = 0b00,
    /// Default USB Power
    DefaultUsbPower = 0b01,
    /// 1.5 A @ 5 V
    Current1_5A = 0b10,
    /// 3.0 A @ 5 V
    Current3_0A = 0b11,
}

impl From<u8> for FastRoleSwapCurrent {
    fn from(value: u8) -> Self {
        match value & 0b11 {
            0b00 => Self::NotSupported,
            0b01 => Self::DefaultUsbPower,
            0b10 => Self::Current1_5A,
            0b11 => Self::Current3_0A,
            _ => unreachable!(),
        }
    }
}

bitfield! {
    /// A Sink Fixed Supply PDO.
    ///
    /// PD 3.3 Tables 6.9 (5 V) and 6.10 (>5 V).
    /// Different from Source Fixed Supply PDO in bits 28-20.
    #[derive(Clone, Copy, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct FixedSupply(pub u32): Debug, FromStorage, IntoStorage {
        /// Fixed supply (00b)
        pub kind: u8 @ 30..=31,
        /// Dual-Role Power - set if Dual-Role Power supported
        pub dual_role_power: bool @ 29,
        /// Higher Capability - set if sink needs more than vSafe5V for full functionality
        pub higher_capability: bool @ 28,
        /// Unconstrained Power - set if external power source is available
        pub unconstrained_power: bool @ 27,
        /// USB Communications Capable
        pub usb_communications_capable: bool @ 26,
        /// Dual-Role Data
        pub dual_role_data: bool @ 25,
        /// Fast Role Swap required USB Type-C Current (bits 24:23)
        pub raw_fast_role_swap: u8 @ 23..=24,
        /// Reserved - shall be set to zero (bits 22:20)
        pub reserved: u8 @ 20..=22,
        /// Voltage in 50 mV units
        pub raw_voltage: u16 @ 10..=19,
        /// Operational Current in 10 mA units
        pub raw_operational_current: u16 @ 0..=9,
    }
}

#[allow(clippy::derivable_impls)]
impl Default for FixedSupply {
    fn default() -> Self {
        Self(0)
    }
}

impl FixedSupply {
    /// Create a new FixedSupply PDO for the required vSafe5V entry.
    ///
    /// All sinks must include at least one PDO at 5 V.
    pub fn new_vsafe5v(operational_current_10ma: u16) -> Self {
        Self::default()
            .with_kind(0b00)
            .with_raw_voltage(100) // 5V = 100 * 50 mV
            .with_raw_operational_current(operational_current_10ma)
    }

    /// Create a new FixedSupply PDO at a specific voltage.
    pub fn new(voltage_50mv: u16, operational_current_10ma: u16) -> Self {
        Self::default()
            .with_kind(0b00)
            .with_raw_voltage(voltage_50mv)
            .with_raw_operational_current(operational_current_10ma)
    }

    /// Get the voltage in standard units.
    pub fn voltage(&self) -> ElectricPotential {
        ElectricPotential::new::<_50millivolts>(self.raw_voltage().into())
    }

    /// Get the operational current in standard units.
    pub fn operational_current(&self) -> ElectricCurrent {
        ElectricCurrent::new::<centiampere>(self.raw_operational_current().into())
    }

    /// Get the Fast Role Swap required current.
    pub fn fast_role_swap(&self) -> FastRoleSwapCurrent {
        FastRoleSwapCurrent::from(self.raw_fast_role_swap())
    }
}

bitfield! {
    /// A Sink Battery Supply PDO.
    ///
    /// Per PD 3.3 Table 6.11 (Battery Supply PDO - Sink).
    #[derive(Clone, Copy, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct Battery(pub u32): Debug, FromStorage, IntoStorage {
        /// Battery (01b)
        pub kind: u8 @ 30..=31,
        /// Maximum Voltage in 50 mV units
        pub raw_max_voltage: u16 @ 20..=29,
        /// Minimum Voltage in 50 mV units
        pub raw_min_voltage: u16 @ 10..=19,
        /// Operational Power in 250 mW units
        pub raw_operational_power: u16 @ 0..=9,
    }
}

impl Battery {
    /// Create a new Battery PDO.
    pub fn new(min_voltage_50mv: u16, max_voltage_50mv: u16, operational_power_250mw: u16) -> Self {
        Self::default()
            .with_kind(0b01)
            .with_raw_min_voltage(min_voltage_50mv)
            .with_raw_max_voltage(max_voltage_50mv)
            .with_raw_operational_power(operational_power_250mw)
    }

    /// Get the maximum voltage in standard units.
    pub fn max_voltage(&self) -> ElectricPotential {
        ElectricPotential::new::<_50millivolts>(self.raw_max_voltage().into())
    }

    /// Get the minimum voltage in standard units.
    pub fn min_voltage(&self) -> ElectricPotential {
        ElectricPotential::new::<_50millivolts>(self.raw_min_voltage().into())
    }

    /// Get the operational power in standard units.
    pub fn operational_power(&self) -> Power {
        Power::new::<_250milliwatts>(self.raw_operational_power().into())
    }
}

#[allow(clippy::derivable_impls)]
impl Default for Battery {
    fn default() -> Self {
        Self(0)
    }
}

bitfield! {
    /// A Sink Variable Supply PDO.
    ///
    /// Per PD 3.3 Table 6.12 (Variable Supply PDO - Sink).
    #[derive(Clone, Copy, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct VariableSupply(pub u32): Debug, FromStorage, IntoStorage {
        /// Variable supply (10b)
        pub kind: u8 @ 30..=31,
        /// Maximum Voltage in 50 mV units
        pub raw_max_voltage: u16 @ 20..=29,
        /// Minimum Voltage in 50 mV units
        pub raw_min_voltage: u16 @ 10..=19,
        /// Operational current in 10 mA units
        pub raw_operational_current: u16 @ 0..=9,
    }
}

impl VariableSupply {
    /// Create a new VariableSupply PDO.
    pub fn new(min_voltage_50mv: u16, max_voltage_50mv: u16, operational_current_10ma: u16) -> Self {
        Self::default()
            .with_kind(0b10)
            .with_raw_min_voltage(min_voltage_50mv)
            .with_raw_max_voltage(max_voltage_50mv)
            .with_raw_operational_current(operational_current_10ma)
    }

    /// Get the maximum voltage in standard units.
    pub fn max_voltage(&self) -> ElectricPotential {
        ElectricPotential::new::<_50millivolts>(self.raw_max_voltage().into())
    }

    /// Get the minimum voltage in standard units.
    pub fn min_voltage(&self) -> ElectricPotential {
        ElectricPotential::new::<_50millivolts>(self.raw_min_voltage().into())
    }

    /// Get the operational current in standard units.
    pub fn operational_current(&self) -> ElectricCurrent {
        ElectricCurrent::new::<centiampere>(self.raw_operational_current().into())
    }
}

#[allow(clippy::derivable_impls)]
impl Default for VariableSupply {
    fn default() -> Self {
        Self(0)
    }
}

bitfield! {
    /// A Sink SPR Programmable Power Supply APDO.
    ///
    /// Per USB PD Spec R3.3 V1.0 Table 6.14.
    #[derive(Clone, Copy, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct SprPps(pub u32): Debug, FromStorage, IntoStorage {
        /// Augmented Power Data Object (11b)
        pub kind: u8 @ 30..=31,
        /// APDO type: PPS (00b)
        pub apdo_kind: u8 @ 28..=29,
        /// Maximum Voltage in 100 mV units (50..=210)
        pub raw_max_voltage: u8 @ 17..=24,
        /// Minimum Voltage in 100 mV units (50; 33 is deprecated)
        pub raw_min_voltage: u8 @ 8..=15,
        /// Maximum Current in 50 mA units (0..=100)
        pub raw_max_current: u8 @ 0..=6,
    }
}

impl SprPps {
    /// Create a new Sink PPS APDO; reserved bits are zero.
    pub fn new(min_voltage_100mv: u8, max_voltage_100mv: u8, max_current_50ma: u8) -> Self {
        Self(0)
            .with_kind(0b11)
            .with_apdo_kind(0b00)
            .with_raw_min_voltage(min_voltage_100mv)
            .with_raw_max_voltage(max_voltage_100mv)
            .with_raw_max_current(max_current_50ma)
    }
}

bitfield! {
    /// A Sink SPR Adjustable Voltage Supply APDO.
    ///
    /// Legacy Sink layout. PD 3.3 Sec. 6.4.1.3.10 forbids sending this APDO.
    #[derive(Clone, Copy, PartialEq, Eq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    pub struct SprAvs(pub u32): Debug, FromStorage, IntoStorage {
        /// Augmented Power Data Object (11b)
        pub kind: u8 @ 30..=31,
        /// APDO type: SPR AVS (10b)
        pub apdo_kind: u8 @ 28..=29,
        /// Maximum current from 9 V to 15 V in 10 mA units (0..=500)
        pub raw_max_current_15v: u16 @ 10..=19,
        /// Maximum current from 15 V to 20 V in 10 mA units (0..=500), 0 when the range ends at 15 V
        pub raw_max_current_20v: u16 @ 0..=9,
    }
}

impl SprAvs {
    /// Construct a legacy Sink SPR AVS APDO. Do not advertise it in Sink_Capabilities.
    pub fn new(max_current_15v_10ma: u16, max_current_20v_10ma: u16) -> Self {
        Self(0)
            .with_kind(0b11)
            .with_apdo_kind(0b10)
            .with_raw_max_current_15v(max_current_15v_10ma)
            .with_raw_max_current_20v(max_current_20v_10ma)
    }
}

/// A Sink Power Data Object.
///
/// Per PD 3.3 Sec. 6.4.1.2, sinks report power levels they can
/// operate at using Fixed, Variable, or Battery PDOs.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SinkPowerDataObject {
    /// Fixed voltage supply requirement.
    FixedSupply(FixedSupply),
    /// Battery supply requirement.
    Battery(Battery),
    /// Variable voltage supply requirement.
    VariableSupply(VariableSupply),
    /// SPR PPS requirement (Table 6.14).
    Pps(SprPps),
    /// Legacy SPR AVS requirement (deprecated, section 6.4.1.3.10).
    SprAvs(SprAvs),
    /// EPR AVS APDO (section 6.4.1.3.12), raw representation.
    #[cfg(feature = "epr")]
    EprAvs(u32),
    /// Reserved APDO subtype, retained without interpreting its fields.
    Unknown(u32),
}

impl SinkPowerDataObject {
    /// Convert the PDO to its raw u32 representation.
    pub fn to_raw(&self) -> u32 {
        match self {
            SinkPowerDataObject::FixedSupply(f) => f.0,
            SinkPowerDataObject::Battery(b) => b.0,
            SinkPowerDataObject::VariableSupply(v) => v.0,
            SinkPowerDataObject::Pps(p) => p.0,
            SinkPowerDataObject::SprAvs(a) => a.0,
            #[cfg(feature = "epr")]
            SinkPowerDataObject::EprAvs(raw) => *raw,
            SinkPowerDataObject::Unknown(raw) => *raw,
        }
    }
}

/// Decode a Sink PDO using its own layouts, not Source PDO flags (Tables 6.6, 6.7,
/// 6.9–6.12, 6.14, 6.15 and 6.17).
pub fn parse_raw_pdo(raw: u32) -> SinkPowerDataObject {
    match raw >> 30 {
        0 => SinkPowerDataObject::FixedSupply(FixedSupply(raw)),
        1 => SinkPowerDataObject::Battery(Battery(raw)),
        2 => SinkPowerDataObject::VariableSupply(VariableSupply(raw)),
        _ => match (raw >> 28) & 3 {
            0 => SinkPowerDataObject::Pps(SprPps(raw)),
            #[cfg(feature = "epr")]
            1 => SinkPowerDataObject::EprAvs(raw),
            2 => SinkPowerDataObject::SprAvs(SprAvs(raw)),
            _ => SinkPowerDataObject::Unknown(raw),
        },
    }
}

/// Seven SPR positions followed by up to four EPR objects (sections 6.5.18 and 6.5.19).
#[cfg(feature = "epr")]
pub(crate) const MAX_CAPABILITIES_LEN: usize = 11;
#[cfg(not(feature = "epr"))]
const MAX_CAPABILITIES_LEN: usize = 7;

/// Sink capabilities message content.
///
/// Contains a list of Power Data Objects describing what power levels the sink
/// can operate at. Per PD 3.3 Sec. 6.4.1.2:
/// - All sinks shall minimally offer one PDO at vSafe5V
/// - Maximum 7 PDOs for SPR mode
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SinkCapabilities(pub Vec<SinkPowerDataObject, MAX_CAPABILITIES_LEN>);

impl SinkCapabilities {
    /// Create new sink capabilities with a single vSafe5V PDO.
    ///
    /// This is the minimum required per PD 3.3 Sec. 6.4.1.2 - all sinks must support 5 V.
    pub fn new_vsafe5v_only(operational_current_10ma: u16) -> Self {
        let mut pdos = Vec::new();
        pdos.push(SinkPowerDataObject::FixedSupply(FixedSupply::new_vsafe5v(
            operational_current_10ma,
        )))
        .ok();
        Self(pdos)
    }

    /// Create sink capabilities from a list of PDOs.
    pub fn new(pdos: Vec<SinkPowerDataObject, MAX_CAPABILITIES_LEN>) -> Self {
        Self(pdos)
    }

    /// PD 3.3 §6.4.1.3.10: retain legacy SPR AVS objects in the codec, but
    /// never advertise them. Keep EPR objects at position eight and above.
    pub(crate) fn for_transmission(mut self) -> Self {
        for i in (0..self.0.len()).rev() {
            if self.0[i].to_raw() >> 28 == 0b1110 {
                self.0.remove(i);
                if i < 7 && self.0.len() >= 7 {
                    // The removal guarantees room for a zero padding PDO.
                    self.0.insert(6, parse_raw_pdo(0)).unwrap();
                }
            }
        }
        self
    }

    /// The sink power data objects.
    pub fn pdos(&self) -> &[SinkPowerDataObject] {
        &self.0
    }

    /// The number of contained sink power data objects.
    pub fn num_objects(&self) -> u8 {
        self.0.len() as u8
    }

    /// Convert to bytes for transmission.
    ///
    /// Each PDO is 4 bytes, little-endian.
    pub fn to_bytes(&self, buffer: &mut [u8]) -> usize {
        let mut offset = 0;
        for pdo in &self.0 {
            let raw = pdo.to_raw();
            buffer[offset..offset + 4].copy_from_slice(&raw.to_le_bytes());
            offset += 4;
        }
        offset
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_spr_avs_is_decoded_but_not_advertised() {
        let mut caps = SinkCapabilities::new_vsafe5v_only(10);
        let legacy = parse_raw_pdo(0xe000_0000);
        assert!(matches!(legacy, SinkPowerDataObject::SprAvs(_)));
        caps.0.push(legacy).unwrap();
        assert_eq!(caps.clone().for_transmission().num_objects(), 1);
        #[cfg(feature = "epr")]
        {
            caps.0.resize(7, parse_raw_pdo(0)).unwrap();
            let epr = parse_raw_pdo(0xd000_0000);
            caps.0.push(epr).unwrap();
            let filtered = caps.for_transmission();
            assert_eq!(filtered.0[7], epr);
            assert!(filtered.0[1..7].iter().all(|pdo| pdo.to_raw() == 0));
        }
    }

    #[test]
    fn spr_pps_sink_apdo_matches_table_6_14() {
        // 5.0-21.0 V, 4.75 A: type 11b, APDO 00b, reserved bits zero.
        let apdo = SprPps::new(50, 210, 95);
        assert_eq!(apdo.0, 0xc1a4_325f);
        let mut caps = Vec::new();
        caps.push(SinkPowerDataObject::FixedSupply(FixedSupply::new_vsafe5v(10)))
            .unwrap();
        caps.push(SinkPowerDataObject::Pps(apdo)).unwrap();
        let mut bytes = [0; 8];
        assert_eq!(SinkCapabilities::new(caps).to_bytes(&mut bytes), 8);
        assert_eq!(bytes, [0x0a, 0x90, 0x01, 0x00, 0x5f, 0x32, 0xa4, 0xc1]);
    }
}
