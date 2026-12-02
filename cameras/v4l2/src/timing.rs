//! Optional diagnostics only: preserve existing V4L2 timestamp conversion.
use super::{read_monotonic_us, wallclock_timestamp_us, DynError, MonotonicToUnixOffset};
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};
use v4l::buffer::Metadata;

const HEADER: &str = "v4l2_sequence,v4l2_timestamp_sec,v4l2_timestamp_usec,v4l2_flags,bytes_used,delivery_monotonic_us,delivery_system_us,clock_read_span_us,dequeue_wait_us,disposition,offset_refreshed,offset_before_us,offset_after_us,anchor_system_us,anchor_monotonic_us,mapped_unix_us,wallclock_fallback,published_us,published_index,dropped_malformed,dropped_empty,processing_end_monotonic_us,previous_log_write_us\n";

pub(super) struct TimingRow {
    sequence: u32,
    sec: i64,
    usec: i64,
    flags: u32,
    bytes: u32,
    delivery_mono: i128,
    delivery_system: u64,
    read_span: i128,
    wait: i128,
    mapping: Option<Mapping>,
}

struct Mapping {
    refreshed: bool,
    before: i128,
    after: i128,
    anchor_system: i128,
    anchor_mono: i128,
    mapped: Option<u64>,
}

impl TimingRow {
    pub(super) fn capture(metadata: &Metadata, wait_start: i128) -> Self {
        let mono = read_monotonic_us();
        let system = wallclock_timestamp_us().unwrap_or(0);
        let after = read_monotonic_us();
        Self {
            sequence: metadata.sequence,
            sec: metadata.timestamp.sec,
            usec: metadata.timestamp.usec,
            flags: metadata.flags.bits(),
            bytes: metadata.bytesused,
            delivery_mono: mono,
            delivery_system: system,
            read_span: after - mono,
            wait: mono - wait_start,
            mapping: None,
        }
    }

    pub(super) fn set_mapping(
        &mut self,
        offset: &MonotonicToUnixOffset,
        before: i128,
        refreshed: bool,
        mapped: Option<u64>,
    ) {
        self.mapping = Some(Mapping {
            refreshed,
            before,
            after: offset.offset_us,
            anchor_system: offset.anchor_system_us,
            anchor_mono: offset.anchor_monotonic_us,
            mapped,
        });
    }

    fn csv(
        &self,
        disposition: &str,
        malformed: u64,
        empty: u64,
        published: Option<(u64, u64)>,
        end: i128,
        previous_write: u128,
    ) -> String {
        fn cell(value: Option<impl ToString>) -> String {
            value.map(|x| x.to_string()).unwrap_or_default()
        }
        let m = self.mapping.as_ref();
        let fields = [
            self.sequence.to_string(),
            self.sec.to_string(),
            self.usec.to_string(),
            self.flags.to_string(),
            self.bytes.to_string(),
            self.delivery_mono.to_string(),
            self.delivery_system.to_string(),
            self.read_span.to_string(),
            self.wait.to_string(),
            disposition.to_owned(),
            cell(m.map(|x| u8::from(x.refreshed))),
            cell(m.map(|x| x.before)),
            cell(m.map(|x| x.after)),
            cell(m.map(|x| x.anchor_system)),
            cell(m.map(|x| x.anchor_mono)),
            cell(m.and_then(|x| x.mapped)),
            cell(m.map(|x| u8::from(x.mapped.is_none()))),
            cell(published.map(|x| x.0)),
            cell(published.map(|x| x.1)),
            malformed.to_string(),
            empty.to_string(),
            end.to_string(),
            previous_write.to_string(),
        ];
        fields.join(",") + "\n"
    }
}

pub(super) struct TimingLog {
    writer: Option<BufWriter<File>>,
    path: PathBuf,
    last_flush: Instant,
    previous_write: u128,
}

impl TimingLog {
    pub(super) fn from_env(identity: &str) -> Result<Self, DynError> {
        // A present, empty common variable explicitly disables logging.
        // Retain the previous command's RealSense variable as a legacy alias.
        let directory = std::env::var_os("ROLLIO_CAMERA_TIMING_LOG_DIR")
            .or_else(|| std::env::var_os("ROLLIO_REALSENSE_TIMING_LOG_DIR"));
        Self::new(directory.as_deref().map(Path::new), identity)
    }

    fn new(directory: Option<&Path>, identity: &str) -> Result<Self, DynError> {
        let mut this = Self {
            writer: None,
            path: PathBuf::new(),
            last_flush: Instant::now(),
            previous_write: 0,
        };
        let Some(directory) = directory.filter(|x| !x.as_os_str().is_empty()) else {
            return Ok(this);
        };
        fs::create_dir_all(directory)?;
        let safe: String = identity
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let session = wallclock_timestamp_us()?;
        // create_new avoids truncation and symlink following; retry collisions.
        for suffix in 0..1000 {
            let path = directory.join(format!(
                "v4l2-{safe}-{}-{session}-{suffix}.csv",
                std::process::id()
            ));
            match OpenOptions::new().write(true).create_new(true).open(&path) {
                Ok(file) => {
                    let mut writer = BufWriter::with_capacity(65536, file);
                    writer.write_all(HEADER.as_bytes())?;
                    writer.flush()?;
                    eprintln!("rollio-device-v4l2: timing CSV enabled: {}", path.display());
                    this.path = path;
                    this.writer = Some(writer);
                    return Ok(this);
                }
                Err(error) if error.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(error) => return Err(error.into()),
            }
        }
        Err("cannot create unique V4L2 timing CSV".into())
    }

    pub(super) fn enabled(&self) -> bool {
        self.writer.is_some()
    }

    pub(super) fn finish(
        &mut self,
        row: Option<TimingRow>,
        disposition: &str,
        malformed: u64,
        empty: u64,
        published: Option<(u64, u64)>,
    ) {
        let Some(row) = row else {
            return;
        };
        let Some(writer) = self.writer.as_mut() else {
            return;
        };
        let end = read_monotonic_us();
        let start = Instant::now();
        let line = row.csv(
            disposition,
            malformed,
            empty,
            published,
            end,
            self.previous_write,
        );
        let result = writer.write_all(line.as_bytes()).and_then(|()| {
            if self.last_flush.elapsed() >= Duration::from_secs(1) {
                writer.flush()?;
                self.last_flush = Instant::now();
            }
            Ok(())
        });
        if let Err(error) = result {
            eprintln!(
                "rollio-device-v4l2: ERROR timing CSV write failed; logging disabled: {}: {error}",
                self.path.display()
            );
            self.writer = None;
        }
        self.previous_write = start.elapsed().as_micros();
    }
}

impl Drop for TimingLog {
    fn drop(&mut self) {
        if let Some(writer) = self.writer.as_mut() {
            if let Err(error) = writer.flush() {
                eprintln!(
                    "rollio-device-v4l2: timing CSV close failed: {}: {error}",
                    self.path.display()
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    struct TestDirectory(PathBuf);
    impl TestDirectory {
        fn new() -> Self {
            // mkdtemp gives each concurrent test its own directory.
            let mut pattern = b"/tmp/rollio-v4l2-timing-XXXXXX\0".to_vec();
            // SAFETY: writable NUL-terminated buffer lives through the call.
            let result = unsafe { libc::mkdtemp(pattern.as_mut_ptr().cast()) };
            assert!(!result.is_null());
            pattern.pop();
            Self(PathBuf::from(String::from_utf8(pattern).unwrap()))
        }
    }
    impl Drop for TestDirectory {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn row() -> TimingRow {
        TimingRow {
            sequence: u32::MAX,
            sec: 123,
            usec: 456,
            flags: 0x2000,
            bytes: 614400,
            delivery_mono: 123000500,
            delivery_system: 1700000000000000,
            read_span: 2,
            wait: 33333,
            mapping: None,
        }
    }

    #[test]
    fn csv_preserves_mapping_and_drop_fields_and_flushes_tail() {
        let dir = TestDirectory::new();
        let path;
        {
            let mut log = TimingLog::new(Some(&dir.0), "third/person-color").unwrap();
            path = log.path.clone();
            let other = TimingLog::new(Some(&dir.0), "third/person-color").unwrap();
            assert_ne!(path, other.path);
            let mut published = row();
            let offset = MonotonicToUnixOffset {
                offset_us: -100,
                anchor_system_us: 200,
                anchor_monotonic_us: 300,
            };
            published.set_mapping(&offset, -80, true, Some(123000356));
            log.finish(Some(published), "published", 0, 0, Some((123000356, 0)));
            log.finish(Some(row()), "malformed_size", 1, 0, None);
            let mut fallback = row();
            fallback.sec = 0;
            fallback.usec = 0;
            fallback.set_mapping(&offset, -100, false, None);
            log.finish(
                Some(fallback),
                "published",
                1,
                0,
                Some((1700000000000000, 1)),
            );
        }
        let text = fs::read_to_string(path).unwrap();
        let mut lines = text.lines();
        let header: Vec<_> = lines.next().unwrap().split(',').collect();
        assert_eq!(header.len(), 23);
        let rows: Vec<_> = lines
            .map(|line| {
                let fields: Vec<_> = line.split(',').collect();
                assert_eq!(fields.len(), header.len());
                header
                    .iter()
                    .copied()
                    .zip(fields)
                    .collect::<HashMap<_, _>>()
            })
            .collect();
        assert_eq!(rows.len(), 3);
        assert_eq!(rows[0]["v4l2_sequence"], "4294967295");
        assert_eq!(rows[0]["offset_after_us"], "-100");
        assert_eq!(rows[0]["published_index"], "0");
        assert_eq!(rows[1]["disposition"], "malformed_size");
        for name in [
            "mapped_unix_us",
            "published_us",
            "published_index",
            "offset_refreshed",
            "wallclock_fallback",
        ] {
            assert_eq!(rows[1][name], "");
        }
        assert_eq!(rows[2]["wallclock_fallback"], "1");
        assert_eq!(rows[2]["mapped_unix_us"], "");
        assert_eq!(rows[2]["published_us"], "1700000000000000");
    }

    #[test]
    fn disabled_and_unwritable_log_paths() {
        let mut disabled = TimingLog::new(None, "none").unwrap();
        assert!(!disabled.enabled());
        disabled.finish(None, "published", 0, 0, None);
        assert!(!TimingLog::new(Some(Path::new("")), "empty")
            .unwrap()
            .enabled());
        let dir = TestDirectory::new();
        let file = dir.0.join("file");
        fs::write(&file, "existing").unwrap();
        assert!(TimingLog::new(Some(&file), "invalid").is_err());
        assert_eq!(fs::read_to_string(file).unwrap(), "existing");
    }

    #[test]
    fn write_failure_disables_diagnostics() {
        let mut log = TimingLog::new(None, "failure").unwrap();
        log.writer = Some(BufWriter::new(
            OpenOptions::new().write(true).open("/dev/full").unwrap(),
        ));
        log.last_flush = Instant::now() - Duration::from_secs(2);
        log.finish(Some(row()), "empty", 0, 1, None);
        assert!(!log.enabled());
    }
}
