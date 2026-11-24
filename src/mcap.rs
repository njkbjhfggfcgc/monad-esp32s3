//! Streaming MCAP recording.
#![allow(dead_code)]
//!
//! Messages are appended to the file incrementally: they are buffered in the
//! current chunk and written to the underlying stream when the chunk reaches
//! its target size or when [`McapRecorder::flush`] is called. This keeps the
//! memory usage bounded and makes the file readable up to the last flush.
//!
//! Call [`McapRecorder::finish`] when the recording is complete so that the
//! summary section and footer are written.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufWriter, Seek, Write};
use std::path::Path;

use anyhow::{Context, Result};
use mcap::records::MessageHeader;
use mcap::write::{WriteOptions, Writer};
use mcap::Compression;

/// Default target size (in bytes) of one uncompressed MCAP chunk.
///
/// Chunks are the unit that is flushed to the SD card. A small value keeps
/// memory usage low and reduces the amount of data lost on power loss, at the
/// cost of a slightly larger file.
pub const DEFAULT_CHUNK_SIZE: u64 = 8 * 1024;

/// A wrapper around `BufWriter<File>` that calls `sync_all` on every `flush`,
/// ensuring data and directory entries (filesize, FAT clusters) are
/// immediately committed to the physical SD card media, while aggregating
/// small writes into 4KB aligned blocks to eliminate FatFS write overhead.
pub struct SyncFile {
    inner: BufWriter<File>,
}

impl SyncFile {
    pub fn new(file: File) -> Self {
        Self {
            inner: BufWriter::with_capacity(4096, file),
        }
    }

    pub fn into_inner(mut self) -> File {
        let _ = self.inner.flush();
        self.inner.into_parts().0
    }
}

impl Write for SyncFile {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.inner.write(buf)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.inner.flush()?;
        // 关键：强制更新 FATFS 文件大小与簇表，防止断电导致 0 字节
        self.inner.get_ref().sync_all()
    }
}

impl Seek for SyncFile {
    fn seek(&mut self, pos: std::io::SeekFrom) -> std::io::Result<u64> {
        self.inner.seek(pos)
    }
}

/// Creates the options used for chunked streaming recordings.
///
/// Compression is disabled: on a microcontroller the CPU cost and the extra
/// memory needed by LZ4/Zstd are usually not worth it.
pub fn streaming_options(chunk_size: u64) -> WriteOptions {
    WriteOptions::new()
        .profile("")
        .library(concat!("monad-esp32s3 ", env!("CARGO_PKG_VERSION")))
        .compression(None)
        .chunk_size(Some(chunk_size))
        .use_chunks(true)
        // 关键：关闭 CRC 计算，彻底消灭 CountingCrcWriter 内部 32KB 批处理缓冲区导致的 OOM (13312 字节分配失败)
        .calculate_chunk_crcs(false)
        .calculate_data_section_crc(false)
        .calculate_summary_section_crc(false)
        .calculate_attachment_crcs(false)
        // 关键：关闭单消息索引，消除 500Hz 采样下每秒数百条索引导致的堆内存暴涨
        .emit_message_indexes(false)
}

/// Creates options for a recording without chunks.
///
/// Every message is written directly to the data section. This uses the least
/// memory but produces a file without indexes; such a file can be post-processed
/// with `mcap recover` if indexed access is needed.
pub fn unchunked_options() -> WriteOptions {
    WriteOptions::new()
        .profile("")
        .library(concat!("monad-esp32s3 ", env!("CARGO_PKG_VERSION")))
        .compression(None)
        .use_chunks(false)
        .calculate_chunk_crcs(false)
        .calculate_data_section_crc(false)
        .calculate_summary_section_crc(false)
        .calculate_attachment_crcs(false)
        .emit_message_indexes(false)
}

/// An MCAP file that is written incrementally.
///
/// The type is generic over the destination so it can also be used with an
/// in-memory buffer or a custom writer in tests.
pub struct McapRecorder<W: Write + Seek> {
    writer: Option<Writer<W>>,
    next_sequence: u32,
    message_count: u64,
}

impl McapRecorder<SyncFile> {
    /// Creates (or truncates) an MCAP file at `path` wrapped in `SyncFile`.
    pub fn create(path: impl AsRef<Path>) -> Result<Self> {
        Self::create_with_chunk_size(path, DEFAULT_CHUNK_SIZE)
    }

    /// Creates an MCAP file with a custom target chunk size.
    pub fn create_with_chunk_size(path: impl AsRef<Path>, chunk_size: u64) -> Result<Self> {
        let path = path.as_ref();
        let file = File::create(path)
            .with_context(|| format!("failed to create MCAP file {}", path.display()))?;
        Self::with_options(SyncFile::new(file), streaming_options(chunk_size))
    }
}

impl<W: Write + Seek> McapRecorder<W> {
    /// Starts a chunked streaming recording using [`DEFAULT_CHUNK_SIZE`].
    pub fn new(writer: W) -> Result<Self> {
        Self::with_options(writer, streaming_options(DEFAULT_CHUNK_SIZE))
    }

    /// Starts a recording with explicit [`WriteOptions`].
    pub fn with_options(writer: W, options: WriteOptions) -> Result<Self> {
        let writer =
            Writer::with_options(writer, options).context("failed to initialize MCAP writer")?;
        Ok(Self {
            writer: Some(writer),
            next_sequence: 0,
            message_count: 0,
        })
    }

    /// Adds a schema and returns its ID.
    pub fn add_schema(&mut self, name: &str, encoding: &str, data: &[u8]) -> Result<u16> {
        self.writer_mut()?
            .add_schema(name, encoding, data)
            .with_context(|| format!("failed to add MCAP schema {name:?}"))
    }

    /// Adds a channel without metadata and returns its ID.
    pub fn add_channel(
        &mut self,
        schema_id: u16,
        topic: &str,
        message_encoding: &str,
    ) -> Result<u16> {
        self.add_channel_with_metadata(schema_id, topic, message_encoding, &BTreeMap::new())
    }

    /// Adds a channel with metadata and returns its ID.
    pub fn add_channel_with_metadata(
        &mut self,
        schema_id: u16,
        topic: &str,
        message_encoding: &str,
        metadata: &BTreeMap<String, String>,
    ) -> Result<u16> {
        self.writer_mut()?
            .add_channel(schema_id, topic, message_encoding, metadata)
            .with_context(|| format!("failed to add MCAP channel {topic:?}"))
    }

    /// Appends a message to a channel that was previously added.
    ///
    /// `log_time` is a timestamp in nanoseconds. The publish time is set to the
    /// same value and the sequence number is assigned automatically.
    pub fn write_message(&mut self, channel_id: u16, log_time: u64, data: &[u8]) -> Result<()> {
        let sequence = self.next_sequence;
        self.next_sequence = self.next_sequence.wrapping_add(1);
        self.write_message_with_times(channel_id, sequence, log_time, log_time, data)
    }

    /// Appends a message with an explicit sequence number and publish time.
    pub fn write_message_with_times(
        &mut self,
        channel_id: u16,
        sequence: u32,
        log_time: u64,
        publish_time: u64,
        data: &[u8],
    ) -> Result<()> {
        let header = MessageHeader {
            channel_id,
            sequence,
            log_time,
            publish_time,
        };

        self.writer_mut()?
            .write_to_known_channel(&header, data)
            .with_context(|| format!("failed to write MCAP message on channel {channel_id}"))?;

        self.message_count += 1;
        Ok(())
    }

    /// Writes the current chunk (if any) and flushes the underlying stream.
    ///
    /// After this returns, everything recorded so far can be read from the
    /// file, even if the device loses power before the next flush.
    pub fn flush(&mut self) -> Result<()> {
        self.writer_mut()?
            .flush()
            .context("failed to flush MCAP recording")
    }

    /// Finishes the recording and writes the summary section and footer.
    ///
    /// This is also called automatically on drop, but calling it explicitly
    /// allows write errors to be handled.
    pub fn finish(&mut self) -> Result<()> {
        let Some(mut writer) = self.writer.take() else {
            return Ok(());
        };

        writer
            .finish()
            .context("failed to finish MCAP recording")?;

        let mut inner = writer.into_inner();
        let _ = inner.flush();

        Ok(())
    }

    /// Finishes the recording and returns the underlying stream.
    ///
    /// Useful for calling `File::sync_all()` after the footer has been written.
    pub fn finish_into_inner(mut self) -> Result<W> {
        let Some(mut writer) = self.writer.take() else {
            anyhow::bail!("MCAP recording has already been finished");
        };

        writer
            .finish()
            .context("failed to finish MCAP recording")?;

        Ok(writer.into_inner())
    }

    /// Number of messages written so far.
    pub fn message_count(&self) -> u64 {
        self.message_count
    }

    /// Returns `true` once [`McapRecorder::finish`] has been called.
    pub fn is_finished(&self) -> bool {
        self.writer.is_none()
    }

    fn writer_mut(&mut self) -> Result<&mut Writer<W>> {
        self.writer
            .as_mut()
            .context("MCAP recording has already been finished")
    }
}

impl<W: Write + Seek> Drop for McapRecorder<W> {
    fn drop(&mut self) {
        if self.writer.is_some() {
            if let Err(err) = self.finish() {
                log::error!("failed to finalize MCAP recording: {err:#}");
            }
        }
    }
}

/// Convenience alias for a recorder writing to a file.
pub type McapFileRecorder = McapRecorder<SyncFile>;

// Keep the `Compression` import meaningful even when only `None` is used: it
// documents that compression is a write option and is intentionally disabled.
const _: Option<Compression> = None;
