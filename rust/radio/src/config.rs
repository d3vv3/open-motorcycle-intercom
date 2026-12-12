//! ESB configuration types.

use crate::error::Error;

/// TX output power.
///
/// Maps to nRF RADIO TXPOWER register values (PS §6.17.10).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TxPower {
    Neg40dBm,
    Neg20dBm,
    Neg16dBm,
    Neg12dBm,
    Neg8dBm,
    Neg4dBm,
    #[default]
    ZeroDbm,
    Pos2dBm,
    Pos3dBm,
    Pos4dBm,
    Pos5dBm,
    Pos6dBm,
    Pos7dBm,
    Pos8dBm,
}

impl TxPower {
    /// Convert to PAC TXPOWER register value.
    pub(crate) fn to_pac(self) -> crate::pac::radio::vals::Txpower {
        use crate::pac::radio::vals::Txpower;
        match self {
            Self::Neg40dBm => Txpower::NEG40_DBM,
            Self::Neg20dBm => Txpower::NEG20_DBM,
            Self::Neg16dBm => Txpower::NEG16_DBM,
            Self::Neg12dBm => Txpower::NEG12_DBM,
            Self::Neg8dBm => Txpower::NEG8_DBM,
            Self::Neg4dBm => Txpower::NEG4_DBM,
            Self::ZeroDbm => Txpower::_0_DBM,
            Self::Pos2dBm => Txpower::POS2_DBM,
            Self::Pos3dBm => Txpower::POS3_DBM,
            Self::Pos4dBm => Txpower::POS4_DBM,
            Self::Pos5dBm => Txpower::POS5_DBM,
            Self::Pos6dBm => Txpower::POS6_DBM,
            Self::Pos7dBm => Txpower::POS7_DBM,
            Self::Pos8dBm => Txpower::POS8_DBM,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Channel, CrcConfig, EsbConfig};
    use crate::error::Error;

    #[test]
    fn default_config_is_valid() {
        assert_eq!(EsbConfig::default().validate(), Ok(()));
    }

    #[test]
    fn payload_length_sets_max_supported_payload_size() {
        for (payload_length, expected) in [
            (0, Err(Error::InvalidParam)),
            (253, Err(Error::InvalidParam)),
            (252, Ok(())),
        ] {
            let config = EsbConfig {
                payload_length,
                ..Default::default()
            };
            assert_eq!(config.validate(), expected);
        }
    }

    #[test]
    fn payload_length_builder_sets_max_payload_size() {
        let config = EsbConfig::default().with_payload_length(64);

        assert_eq!(config.payload_length, 64);
        assert_eq!(config.validate(), Ok(()));
    }

    #[test]
    fn channel_and_crc_length_are_bounded() {
        let config = EsbConfig {
            channel: Channel(101),
            ..Default::default()
        };
        assert_eq!(config.validate(), Err(Error::InvalidParam));
        let config = EsbConfig {
            crc: CrcConfig {
                length: 3,
                ..Default::default()
            },
            ..Default::default()
        };
        assert_eq!(config.validate(), Err(Error::InvalidParam));
    }
}

/// ESB protocol bitrate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Bitrate {
    /// 1 Mbps (longer range, lower current).
    Mbps1,
    /// 2 Mbps (shorter range, higher throughput) — default for ESB.
    #[default]
    Mbps2,
}

/// ESB RF channel (0–100, maps to 2400–2500 MHz).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel(pub u8);

impl Channel {
    /// Minimum channel value.
    pub const MIN: u8 = 0;
    /// Maximum channel value.
    pub const MAX: u8 = 100;
}

impl Default for Channel {
    fn default() -> Self {
        Self(2)
    }
}

/// CRC configuration.
///
/// For standard ESB CRC16, the full polynomial is 0x11021. Configuration
/// stores its lower 16 bits; the register layer adds the degree bit when
/// writing the 24-bit CRCPOLY register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrcConfig {
    /// CRC length in bytes: 0 (off), 1, or 2.
    pub length: u8,
    /// Initial CRC value.
    pub init: u16,
    /// Polynomial (lower bits; the register layer adds the degree bit).
    pub poly: u16,
}

impl Default for CrcConfig {
    fn default() -> Self {
        Self {
            length: 2,
            init: 0xFFFF,
            poly: 0x1021,
        }
    }
}

/// Top-level ESB configuration.
#[derive(Debug, Clone)]
pub struct EsbConfig {
    /// Bitrate (1 or 2 Mbps).
    pub bitrate: Bitrate,
    /// RF channel (0–100).
    pub channel: Channel,
    /// CRC configuration.
    pub crc: CrcConfig,
    /// Maximum payload length accepted by software and RADIO EasyDMA (1–252 bytes).
    pub payload_length: u8,
    /// TX output power.
    pub tx_power: TxPower,
}

impl Default for EsbConfig {
    fn default() -> Self {
        Self {
            bitrate: Bitrate::default(),
            channel: Channel::default(),
            crc: CrcConfig::default(),
            payload_length: 32,
            tx_power: TxPower::default(),
        }
    }
}

impl EsbConfig {
    /// Return a copy of this config with a different maximum payload length.
    ///
    /// This is a convenience for higher-level protocols that need payloads
    /// larger than the ESB-compatible 32-byte default. The value is still
    /// checked by [`validate`](Self::validate); valid lengths are 1–252 bytes.
    pub const fn with_payload_length(mut self, payload_length: u8) -> Self {
        self.payload_length = payload_length;
        self
    }

    /// Validate configuration against Nordic ESB constraints.
    ///
    /// Returns `Ok(())` if valid, `Err(Error::InvalidParam)` otherwise.
    pub fn validate(&self) -> Result<(), Error> {
        // Payload length
        if self.payload_length > 252 || self.payload_length == 0 {
            return Err(Error::InvalidParam);
        }

        // Channel range
        if self.channel.0 > Channel::MAX {
            return Err(Error::InvalidParam);
        }

        // CRC length: 0, 1, or 2
        if self.crc.length > 2 {
            return Err(Error::InvalidParam);
        }

        Ok(())
    }
}
