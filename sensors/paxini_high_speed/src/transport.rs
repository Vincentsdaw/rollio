//! Blocking serial transport for one PaXini high-speed communication board.

use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::time::{Duration, Instant};

use serialport::{ClearBuffer, DataBits, FlowControl, Parity, SerialPort, StopBits};
use thiserror::Error;

use crate::protocol::{
    self, ProtocolError, RegisterResponse, S1610_DATA_BYTES, S1610_POINT_COUNT, SERIAL_BAUD_RATE,
};

// A complete S1610 response takes under 1 ms on the wire at 921600 baud.
// serialport::read waits for this timeout when the caller's buffer is larger
// than the frame, so a 10 ms timeout capped two sequential modules near 28 Hz.
const SERIAL_READ_TIMEOUT: Duration = Duration::from_millis(1);
const DEFAULT_COMMAND_TIMEOUT: Duration = Duration::from_millis(500);
const CALIBRATION_TIMEOUT: Duration = Duration::from_secs(2);
const MAX_RESPONSE_FRAME_BYTES: usize = 1024;

#[derive(Debug, Clone)]
pub struct BoardInfo {
    pub version: Vec<u8>,
    pub connected_modules: Vec<u8>,
    pub point_counts: BTreeMap<u8, u16>,
}

#[derive(Debug, Error)]
pub enum TransportError {
    #[error("failed to open PaXini high-speed serial port {path}: {source}")]
    Open {
        path: String,
        source: serialport::Error,
    },
    #[error("serial-port operation failed: {0}")]
    Serial(#[from] serialport::Error),
    #[error("serial I/O failed: {0}")]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Protocol(#[from] ProtocolError),
    #[error("timed out after {timeout_ms} ms waiting for a PaXini response")]
    Timeout { timeout_ms: u128 },
    #[error("PaXini response declared an unreasonable frame length: {0} bytes")]
    FrameTooLarge(usize),
    #[error("module {module_id} reports {actual} distribution points, expected {expected}")]
    PointCountMismatch {
        module_id: u8,
        expected: u16,
        actual: u16,
    },
    #[error("PaXini no-load calibration returned unexpected status bytes {0:?}")]
    CalibrationRejected(Vec<u8>),
}

pub struct HighSpeedTransport {
    port: Box<dyn SerialPort>,
}

impl HighSpeedTransport {
    pub fn open(path: &str) -> Result<Self, TransportError> {
        let port = serialport::new(path, SERIAL_BAUD_RATE)
            .data_bits(DataBits::Eight)
            .flow_control(FlowControl::None)
            .parity(Parity::None)
            .stop_bits(StopBits::One)
            .timeout(SERIAL_READ_TIMEOUT)
            .open()
            .map_err(|source| TransportError::Open {
                path: path.to_owned(),
                source,
            })?;
        Ok(Self { port })
    }

    /// The high-speed board supports both streaming and request/response.
    /// Rollio uses request/response so two configured channels never compete
    /// for a stream; disable streaming without issuing a tare or reset.
    pub fn disable_auto_return(&mut self) -> Result<(), TransportError> {
        let request = protocol::build_write_register(protocol::AUTO_RETURN_REGISTER, &[0])?;
        self.port.clear(ClearBuffer::Input)?;
        self.port.write_all(&request)?;
        self.port.flush()?;
        std::thread::sleep(Duration::from_millis(25));
        self.port.clear(ClearBuffer::Input)?;
        Ok(())
    }

    pub fn read_register(&mut self, register: u16, length: u16) -> Result<Vec<u8>, TransportError> {
        let request = protocol::build_read_register(register, length)?;
        let response = self.transact(&request, DEFAULT_COMMAND_TIMEOUT)?;
        Ok(protocol::ensure_response(response, protocol::FUNC_READ, register)?.data)
    }

    pub fn get_version(&mut self) -> Result<Vec<u8>, TransportError> {
        self.read_register(protocol::VERSION_REGISTER, protocol::VERSION_BYTES)
    }

    pub fn connected_modules(&mut self) -> Result<Vec<u8>, TransportError> {
        let bitmap = self.read_register(
            protocol::CONNECTED_MODULES_REGISTER,
            protocol::CONNECTED_MODULES_BYTES,
        )?;
        Ok(protocol::connected_modules(&bitmap))
    }

    pub fn point_count(&mut self, module_id: u8) -> Result<u16, TransportError> {
        let register = protocol::point_count_register(module_id)?;
        let data = self.read_register(register, 2)?;
        Ok(u16::from_le_bytes([data[0], data[1]]))
    }

    pub fn initialize(&mut self, module_ids: &[u8]) -> Result<BoardInfo, TransportError> {
        self.disable_auto_return()?;
        let version = self.get_version()?;
        let connected_modules = self.connected_modules()?;
        let mut point_counts = BTreeMap::new();
        for &module_id in module_ids {
            let count = self.point_count(module_id)?;
            if count != S1610_POINT_COUNT as u16 {
                return Err(TransportError::PointCountMismatch {
                    module_id,
                    expected: S1610_POINT_COUNT as u16,
                    actual: count,
                });
            }
            point_counts.insert(module_id, count);
        }
        Ok(BoardInfo {
            version,
            connected_modules,
            point_counts,
        })
    }

    /// Perform one blocking no-load calibration using the vendor command.
    pub fn calibrate_no_load(&mut self) -> Result<(), TransportError> {
        let request = protocol::build_calibration_request()?;
        let response = self.transact(&request, CALIBRATION_TIMEOUT)?;
        let response = protocol::ensure_response(
            response,
            protocol::FUNC_CALIBRATE,
            protocol::CALIBRATION_REGISTER,
        )?;
        if response.data.is_empty() || response.data == [0] {
            Ok(())
        } else {
            Err(TransportError::CalibrationRejected(response.data))
        }
    }

    pub fn read_s1610(&mut self, module_id: u8) -> Result<[u8; S1610_DATA_BYTES], TransportError> {
        let register = protocol::distribution_register(module_id)?;
        let data = self.read_register(register, S1610_DATA_BYTES as u16)?;
        Ok(protocol::extract_s1610_data(data)?)
    }

    fn transact(
        &mut self,
        request: &[u8],
        timeout: Duration,
    ) -> Result<RegisterResponse, TransportError> {
        self.port.clear(ClearBuffer::Input)?;
        self.port.write_all(request)?;
        self.port.flush()?;
        let raw = self.read_frame(timeout)?;
        Ok(protocol::parse_response(&raw)?)
    }

    fn read_frame(&mut self, timeout: Duration) -> Result<Vec<u8>, TransportError> {
        let deadline = Instant::now() + timeout;
        let mut buffer = Vec::with_capacity(128);
        let mut chunk = [0u8; 256];

        loop {
            if let Some((start, frame_len)) = protocol::response_frame_bounds(&buffer) {
                if frame_len > MAX_RESPONSE_FRAME_BYTES {
                    return Err(TransportError::FrameTooLarge(frame_len));
                }
                if buffer.len() >= start + frame_len {
                    return Ok(buffer[start..start + frame_len].to_vec());
                }
            }
            if Instant::now() >= deadline {
                return Err(TransportError::Timeout {
                    timeout_ms: timeout.as_millis(),
                });
            }
            match self.port.read(&mut chunk) {
                Ok(0) => {}
                Ok(count) => {
                    buffer.extend_from_slice(&chunk[..count]);
                    if buffer.len() > MAX_RESPONSE_FRAME_BYTES * 2 {
                        return Err(TransportError::FrameTooLarge(buffer.len()));
                    }
                }
                Err(error)
                    if matches!(
                        error.kind(),
                        std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                    ) => {}
                Err(error) => return Err(error.into()),
            }
        }
    }
}
