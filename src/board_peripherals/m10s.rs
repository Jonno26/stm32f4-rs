use crate::prelude::*;
use embassy_time::Timer;
use embedded_hal_async::i2c::I2c as AsyncI2c;

pub const MAX_CFG_VALSET_PAYLOAD_LEN: usize = 772;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CfgValSetLayers(u8);

impl CfgValSetLayers {
    pub const RAM: Self = Self(0x01);
    pub const BBR: Self = Self(0x02);
    pub const FLASH: Self = Self(0x04);

    pub const fn bits(self) -> u8 {
        self.0
    }

    pub const fn ram_bbr() -> Self {
        Self(Self::RAM.0 | Self::BBR.0)
    }

    pub const fn ram_flash() -> Self {
        Self(Self::RAM.0 | Self::FLASH.0)
    }

    pub const fn bbr_flash() -> Self {
        Self(Self::BBR.0 | Self::FLASH.0)
    }
}

#[derive(Debug)]
pub enum MaxM10sConfigError<E> {
    PayloadTooLarge,
    I2c(E),
}

pub struct MaxM10s<I2C> {
    pub i2c: I2C,
}

impl<I2C> MaxM10s<I2C>
{
    pub fn new(i2c: I2C) -> Self {
        Self { i2c }
    }
}

pub trait MaxM10sI2cHal {
    type Error;

    async fn current_address_read(&mut self, buf: &mut [u8])
        -> Result<(), Self::Error>;

    async fn random_address_read(
        &mut self,
        register: u8,
        buf: &mut [u8],
    ) -> Result<(), Self::Error>;

    async fn bytes_available_to_read(
        &mut self,
    ) -> Result<[u8; 2], Self::Error>;
}

impl<I2C> MaxM10sI2cHal for MaxM10s<I2C>
where
    I2C: AsyncI2c,
{
    type Error = I2C::Error;

    async fn current_address_read(&mut self, buf: &mut [u8]) -> Result<(), Self::Error> {
        self.i2c.read(MAX_M10S_ADDRESS, buf).await
    }

    async fn random_address_read(
        &mut self,
        register: u8,
        buf: &mut [u8],
    ) -> Result<(), Self::Error> {
        self.i2c
            .write_read(MAX_M10S_ADDRESS, &[register], buf)
            .await
    }

    async fn bytes_available_to_read(
        &mut self,
    ) -> Result<[u8; 2], Self::Error> {
        let mut r_buf: [u8; 2] = [0; 2];
        self.random_address_read(MAX_M10S_NUM_BYTES_HIGH_ADDR, &mut r_buf)
            .await?;
        Ok(r_buf)
    }
}

pub struct MaxM10sDriver<I2C> {
    pub max_m10s: MaxM10s<I2C>,
    pub parser: Parser<FixedBuffer<2048>>,
}

impl<I2C> MaxM10sDriver<I2C> {
    pub fn new(max_m10s: MaxM10s<I2C>) -> Self {
        let parser: Parser<FixedBuffer<2048>> = ParserBuilder::new()
            .with_protocol::<Proto33>()
            .with_fixed_buffer::<2048>();

        Self { max_m10s, parser }
    }

    pub fn calculate_checksum(msg: &[u8]) -> (u8, u8) {
        let mut ck_a: u8 = 0;
        let mut ck_b: u8 = 0;
        for &byte in msg {
            ck_a = ck_a.wrapping_add(byte);
            ck_b = ck_b.wrapping_add(ck_a);
        }
        (ck_a, ck_b)
    }
}

impl<I2C> MaxM10sDriver<I2C>
where
    I2C: AsyncI2c,
{

    pub async fn get_version(&mut self) -> Result<(), MaxM10sConfigError<I2C::Error>> {
        let mut buf: [u8; 256] = [0; 256];
        self.send_ubx_message(MonVer::CLASS, MonVer::ID, &[])
            .await?;

        loop {
            self.send_ubx_message(MonVer::CLASS, MonVer::ID, &[])
                .await?;

            // let x = self.bytes_available_to_read();
            // bytes_available = u16::from_be_bytes(x);
            // info!("bytes available to read is: {}", bytes_available);
            self.max_m10s
                .random_address_read(MAX_M10S_DATA_ADDR, &mut buf)
                .await
                .map_err(MaxM10sConfigError::I2c)?;

            let mut it = self.parser.consume_ubx(&buf);

            let packet_found = Self::find_packet_in_parser(&mut it);

            if packet_found {
                return Ok(());
            }

            Timer::after(Duration::from_millis(100)).await;
        }
    }

    pub async fn get_pvt(&mut self) -> Result<(), MaxM10sConfigError<I2C::Error>> {
        let mut buf: [u8; 256] = [0; 256];
        // Send NavPvt using send_ubx_message(NavPvt::CLASS, NavPvt::ID, &[]).
        // let mut bytes_available: u16 = 0;
        // while bytes_available < 1500 {
        //     let x = self.bytes_available_to_read();
        //     bytes_available = u16::from_be_bytes(x);
        //     info!("bytes available to read is: {}", bytes_available);
        //     // block_for(Duration::from_millis(1000));
        // }
        // block_for(Duration::from_millis(1000));
        // register pointer should now be at 0xFF since we already read from 0xFD and 0xFE
        // self.current_address_read(&mut buf);
        // let x = self.bytes_available_to_read();
        // bytes_available = u16::from_be_bytes(x);
        // info!("bytes available to read is: {}", bytes_available);
        loop {
            self.send_ubx_message(NavPvt::CLASS, NavPvt::ID, &[])
                .await?;

            self.max_m10s
                .random_address_read(MAX_M10S_DATA_ADDR, &mut buf)
                .await
                .map_err(MaxM10sConfigError::I2c)?;

            let mut it: ublox::UbxParserIter<'_, FixedBuffer<2048>> = self.parser.consume_ubx(&buf);

            let packet_found = Self::find_packet_in_parser(&mut it);

            if packet_found {
                return Ok(());
            }

            Timer::after(Duration::from_millis(100)).await;
        }
    }

    pub async fn get_sec_sig_msg(&mut self) -> Result<(), MaxM10sConfigError<I2C::Error>> {
        let mut buf: [u8; 512] = [0; 512];
        self.send_ubx_message(SecSig::CLASS, SecSig::ID, &[])
            .await?;

        loop {
            self.send_ubx_message(SecSig::CLASS, SecSig::ID, &[])
                .await?;

            // let x = self.bytes_available_to_read();
            // bytes_available = u16::from_be_bytes(x);
            // info!("bytes available to read is: {}", bytes_available);
            self.max_m10s
                .random_address_read(MAX_M10S_DATA_ADDR, &mut buf)
                .await
                .map_err(MaxM10sConfigError::I2c)?;

            let mut it = self.parser.consume_ubx(&buf);

            let packet_found = Self::find_packet_in_parser(&mut it);

            if packet_found {
                return Ok(());
            }

            Timer::after(Duration::from_millis(500)).await;
            info!("could find proto33 packet ");
        }
    }

    pub async fn get_navsat(&mut self) -> Result<(), MaxM10sConfigError<I2C::Error>> {
        let mut buf: [u8; 512] = [0; 512];
        self.send_ubx_message(NavSat::CLASS, NavSat::ID, &[])
            .await?;

        loop {
            self.send_ubx_message(NavSat::CLASS, NavSat::ID, &[])
                .await?;

            // let x = self.bytes_available_to_read();
            // bytes_available = u16::from_be_bytes(x);
            // info!("bytes available to read is: {}", bytes_available);
            self.max_m10s
                .random_address_read(MAX_M10S_DATA_ADDR, &mut buf)
                .await
                .map_err(MaxM10sConfigError::I2c)?;

            let mut it = self.parser.consume_ubx(&buf);

            let packet_found = Self::find_packet_in_parser(&mut it);

            if packet_found {
                return Ok(());
            }

            Timer::after(Duration::from_millis(500)).await;
            info!("could find proto33 packet ");
        }
    }

    /// Send a UBX-CFG-VALSET (class 0x06, ID 0x8a) configuration message.
    ///
    /// `cfg_data` is the variable payload section containing configuration
    /// key/value pairs in little-endian key-ID order, and must be no more than
    /// 768 bytes. Payloads containing CFG configuration data for more than 64
    /// key/value pairs are rejected by the receiver.
    pub async fn send_cfg_valset(
        &mut self,
        layers: CfgValSetLayers,
        cfg_data: &[u8],
    ) -> Result<(), MaxM10sConfigError<I2C::Error>> {
        const HEADER_LEN: usize = 4;
        if cfg_data.len() > MAX_CFG_VALSET_PAYLOAD_LEN - HEADER_LEN {
            return Err(MaxM10sConfigError::PayloadTooLarge);
        }

        let mut payload: [u8; MAX_CFG_VALSET_PAYLOAD_LEN] = [0; MAX_CFG_VALSET_PAYLOAD_LEN];
        payload[0] = 0x00; // version
        payload[1] = layers.bits();
        // payload[2..4] are reserved and remain zero.
        payload[HEADER_LEN..HEADER_LEN + cfg_data.len()].copy_from_slice(cfg_data);

        self.send_configuration_message(&payload[..HEADER_LEN + cfg_data.len()])
            .await
    }

    /// Send the payload of a UBX-CFG-VALSET message (class 0x06, ID 0x8a).
    pub async fn send_configuration_message(
        &mut self,
        payload: &[u8],
    ) -> Result<(), MaxM10sConfigError<I2C::Error>> {
        self.send_ubx_message(0x06, 0x8a, payload).await
    }

    /// Send an arbitrary UBX frame to the MAX-M10S.
    ///
    /// The frame is built according to the UBX format:
    /// sync, class, ID, little-endian U2 payload length, payload, CK_A, CK_B.
    pub async fn send_ubx_message(
        &mut self,
        class: u8,
        id: u8,
        payload: &[u8],
    ) -> Result<(), MaxM10sConfigError<I2C::Error>> {
        if payload.len() > u16::MAX as usize {
            return Err(MaxM10sConfigError::PayloadTooLarge);
        }

        let payload_len = payload.len();
        if payload_len > 772 {
            return Err(MaxM10sConfigError::PayloadTooLarge);
        }

        let mut frame: [u8; 780] = [0; 780];
        frame[0] = MAX_M10S_SYNC_BYTE1;
        frame[1] = MAX_M10S_SYNC_BYTE2;
        frame[2] = class;
        frame[3] = id;

        let length_bytes = (payload_len as u16).to_le_bytes();
        frame[4] = length_bytes[0];
        frame[5] = length_bytes[1];
        frame[6..6 + payload_len].copy_from_slice(payload);

        let (ck_a, ck_b) = Self::calculate_checksum(&frame[2..6 + payload_len]);
        let checksum_offset = 6 + payload_len;
        frame[checksum_offset] = ck_a;
        frame[checksum_offset + 1] = ck_b;

        self.max_m10s
            .i2c
            .write(MAX_M10S_ADDRESS, &frame[..checksum_offset + 2])
            .await
            .map_err(MaxM10sConfigError::I2c)
    }

    fn find_packet_in_parser(it: &mut ublox::UbxParserIter<'_, FixedBuffer<2048>>) -> bool {
        match it.next() {
            Some(Ok(UbxPacket::Proto33(p))) => {
                info!("proto33 packet received");
                Self::handle_packet_proto33(p);
                return true;
            }

            Some(Err(e)) => match e {
                ParserError::InvalidChecksum { expect, got } => {
                    error!(
                        "PARSER ERROR - INVALID CHECKSUM - expected {:02X} but got {:02X}",
                        expect, got
                    );
                    return false;
                }
                ParserError::InvalidField { packet, field } => {
                    error!(
                        "PARSER ERROR - INVALID FIELD - packet: {}, field: {}",
                        packet, field
                    );
                    return false;
                }
                ParserError::InvalidPacketLen {
                    packet,
                    expect,
                    got,
                } => {
                    error!(
                        "PARSER ERROR - INVALID PACKET LENGTH- packet: {}, expected: {}, got: {}",
                        packet, expect, got
                    );
                    return false;
                }
                ParserError::OutOfMemory { required_size } => {
                    error!(
                        "PARSER ERROR - Parser Buffer Too Small - required size: {}",
                        required_size
                    );
                    return false;
                }
            },
            None => {
                // debug!("No more packets to parse - buffer cannot yield another full packet");
                // The internal buffer is now empty
                // break;
                return false;
            }
        }
    }

    fn handle_packet_proto33(p: PacketRef) {
        info!("Received UBX packet");
        match p {
            PacketRef::NavPvt(nav_pvt) => {
                info!("================================");
                info!("Payload length: {} [bytes]", nav_pvt.payload_len());

                match nav_pvt.fix_type() {
                    ublox::GnssFixType::NoFix => info!("No Fix"),
                    ublox::GnssFixType::DeadReckoningOnly => info!("Dead Reckoning only"),
                    ublox::GnssFixType::Fix2D => info!("2D Fix"),
                    ublox::GnssFixType::Fix3D => info!("3D Fix"),
                    ublox::GnssFixType::GPSPlusDeadReckoning => {
                        info!("GNSS + dead reckoning combined")
                    }
                    ublox::GnssFixType::TimeOnlyFix => info!("Time only fix"),
                    _ => info!("Unknown fix type"),
                }

                info!("Ground Speed: {} [m/s]", nav_pvt.ground_speed_2d());
                info!("Latitude: {} [degrees]", nav_pvt.latitude());
                info!("Longitude: {} [degrees]", nav_pvt.longitude());
                info!("Height: {} [m]", nav_pvt.height_msl());
                info!(
                    "# of Satellites used in solution: {}",
                    nav_pvt.num_satellites()
                );
                info!(
                    "UTC Date: {}-{}-{}",
                    nav_pvt.year(),
                    nav_pvt.month(),
                    nav_pvt.day()
                );
                info!(
                    "UTC Time: {}:{}:{}",
                    nav_pvt.hour(),
                    nav_pvt.min(),
                    nav_pvt.sec()
                );
                info!(
                    "Horizontal Accuracy Estimate: {} [mm]",
                    nav_pvt.horizontal_accuracy()
                );
                info!(
                    "Vertical Accuracy Estimate: {} [mm]",
                    nav_pvt.vertical_accuracy()
                );
                info!("Time Accuracy Estimate: {} [ns]", nav_pvt.time_accuracy());
                info!("================================");
            }

            PacketRef::MonVer(mon_ver) => {
                debug!("Hardware Version: {}", mon_ver.hardware_version());
                debug!("Firmware Version: {}", mon_ver.software_version());
            }

            PacketRef::SecSig(sec_sig) => {
                info!(
                    "Jamming detection: {}",
                    sec_sig.sig_sec_flags().jam_det_enabled,
                );
                info!(
                    "Spoofing detection: {}",
                    sec_sig.sig_sec_flags().spf_det_enabled
                );

                match sec_sig.sig_sec_flags().jamming_state {
                    ublox::sec_sig::JammingState::Unknown => info!("Unknown jamming state"),
                    ublox::sec_sig::JammingState::Ok => info!("No jamming indicated"),
                    ublox::sec_sig::JammingState::Warning => {
                        info!("Jamming intereference detected but fix is ok")
                    }
                    ublox::sec_sig::JammingState::Critical => {
                        info!("Jamming intereference detected and no fix")
                    }
                    _ => info!("Warning; Jamming Detected!"),
                }
            }

            PacketRef::RxmCor(r) => {
                let eb_no = r.ebno();
                info!("eb_now is: {}", eb_no);
            }

            PacketRef::RxmRawx(_) => {}

            PacketRef::RxmRtcm(_) => {}

            PacketRef::RxmSfrbx(_) => {}

            PacketRef::NavSat(nav_sat) => {
                info!("Number of SVs detected: {}, ", &nav_sat.num_svs());

                for sv in nav_sat.svs() {
                    let sv_id = sv.sv_id();
                    let gnss_id = sv.gnss_id();
                    let cno = sv.cno(); // Carrier-to-noise ratio (dBHz)

                    println!(
                        "GNSS: {:?}, SV ID: {}, Signal Strength (C/N0): {} dBHz",
                        gnss_id, sv_id, cno
                    );
                }
            }

            _ => (),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calculate_checksum_matches_fletcher_variant() {
        assert_eq!(
            MaxM10sDriver::<TestI2c>::calculate_checksum(&[0x06, 0x8a, 0x00, 0x00]),
            (0x90, 0x60)
        );
    }

    #[test]
    fn parser_accepts_protocol33_mon_ver_packet() {
        let mut frame = [0u8; 48];
        frame[0] = MAX_M10S_SYNC_BYTE1;
        frame[1] = MAX_M10S_SYNC_BYTE2;
        frame[2] = MonVer::CLASS;
        frame[3] = MonVer::ID;
        frame[4] = 40;
        frame[5] = 0;

        let software = b"TEST-SW";
        frame[6..6 + software.len()].copy_from_slice(software);
        let hardware = b"TEST-HW";
        frame[36..36 + hardware.len()].copy_from_slice(hardware);

        let (ck_a, ck_b) = MaxM10sDriver::<TestI2c>::calculate_checksum(&frame[2..46]);
        frame[46] = ck_a;
        frame[47] = ck_b;

        let mut parser: Parser<FixedBuffer<2048>> = ParserBuilder::new()
            .with_protocol::<Proto33>()
            .with_fixed_buffer::<2048>();
        let mut packets = parser.consume_ubx(&frame);

        assert!(matches!(packets.next(), Some(Ok(UbxPacket::Proto33(_)))));
    }

    struct TestI2c;
}
