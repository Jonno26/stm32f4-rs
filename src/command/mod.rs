#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, defmt::Format)]
pub enum Command {
    /// Temperature and humidity together, as a [`Telemetry`] (see [`Telemetry::to_bytes`]).
    GetTelemetry = 0,
    GetTemp = 1,
    GetHumidity = 2,
    GetGpsCord = 3,
    UnknownCommand = 4,
}

impl Command {
    pub fn convert_from(int: u8) -> Self {
        match int {
            0 => Command::GetTelemetry,
            1 => Command::GetTemp,
            2 => Command::GetHumidity,
            3 => Command::GetGpsCord,
            _ => Command::UnknownCommand,
        }
    }
}

/// A temperature and humidity reading, sent by a node in reply to [`Command::GetTelemetry`].
///
/// On the wire it is [`Telemetry::WIRE_LEN`] bytes: `temp_c` then `humidity`, each a
/// big-endian `f32`.
///
/// Todo add gps coords, imu measurement (device handled/moved indicator)
#[derive(Debug, Default, Clone, Copy, PartialEq, defmt::Format)]
pub struct Telemetry {
    /// Temperature in degrees Celsius.
    pub temp_c: f32,
    /// Relative humidity in percent.
    pub humidity: f32,
}

impl Telemetry {
    /// Encoded size in bytes.
    pub const WIRE_LEN: usize = 8;

    /// Encodes as `temp_c` then `humidity`, each a big-endian `f32`.
    pub fn to_bytes(&self) -> [u8; Self::WIRE_LEN] {
        let mut out = [0u8; Self::WIRE_LEN];
        out[..4].copy_from_slice(&self.temp_c.to_be_bytes());
        out[4..].copy_from_slice(&self.humidity.to_be_bytes());
        out
    }

    /// Decodes the format written by [`Telemetry::to_bytes`]. Returns `None` if `bytes` is
    /// not exactly [`Telemetry::WIRE_LEN`] long.
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        let bytes: &[u8; Self::WIRE_LEN] = bytes.try_into().ok()?;
        let (temp, hum) = bytes.split_at(4);
        Some(Self {
            temp_c: f32::from_be_bytes(temp.try_into().ok()?),
            humidity: f32::from_be_bytes(hum.try_into().ok()?),
        })
    }
}
