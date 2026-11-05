#![allow(unknown_lints)]
#![allow(unexpected_cfgs)]

use std::cell::RefCell;
use std::ffi::CStr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::hal::units::*;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use log::{error, info, warn};

mod ads1115;
mod mcap;
mod mpu6050;
mod sdcard;
mod web;

use ads1115::{Ads1115, DataRate, PgaGain, ADS1115_I2C_ADDR_GND};
use mcap::{McapRecorder, SyncFile};
use mpu6050::{AccelScale, DlpfConfig, GyroScale, Mpu6050, MPU6050_I2C_ADDR_DEFAULT};
use sdcard::SdCard;
use web::{init_wifi_ap, start_web_server, AuthStore, RecordControl};

/// 采样与系统时序配置
pub const SAMPLE_RATE_HZ: u32 = 100; // 100 Hz 高频硬实时采样
pub const SAMPLE_INTERVAL: Duration = Duration::from_millis(10); // 10 ms 周期
pub const QUEUE_CAPACITY: usize = 128; // 队列容量 (在 100Hz 下提供 1.28 秒完全抗抖动缓冲)
pub const LOG_INTERVAL_FRAMES: u64 = 100; // 每 100 帧 (1 秒) 输出一次摘要日志和物理落盘
pub const SEGMENT_FRAMES: u64 = 6000; // 每 6000 帧 (1 分钟) 自动切卷一次并写入 Footer

/// 预编译的 Protobuf FileDescriptorSet 二进制描述符 (内嵌在 MCAP 文件头中，PlotJuggler 开箱自解析)
const TELEMETRY_DESCRIPTOR_SET: &[u8] = include_bytes!("telemetry.desc");

/// 紧凑的跨线程传感器数据帧 (64 字节纯 POD，零堆分配)
#[derive(Debug, Clone, Copy, Default)]
pub struct SensorFrame {
    pub seq: u64,
    pub timestamp_ns: u64,
    pub t_ms: u64,
    pub accel_g: [f32; 3],
    pub gyro_deg_s: [f32; 3],
    pub temp_c: f32,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub disp1_mm: f32,
    pub disp2_mm: f32,
}

impl SensorFrame {
    /// 以严格的 Google Protobuf wire format 二进制格式进行序列化
    /// 对应的 protobuf 定义为 telemetry.SensorReading
    /// 纯栈操作、零堆分配，编码耗时 < 1 微秒
    #[inline]
    pub fn encode_protobuf(&self, buf: &mut [u8]) -> usize {
        let mut idx = 0;

        // 辅助闭包：追加 varint
        let put_varint = |val: u64, buf: &mut [u8], idx: &mut usize| {
            let mut v = val;
            while v >= 0x80 {
                buf[*idx] = ((v & 0x7F) | 0x80) as u8;
                *idx += 1;
                v >>= 7;
            }
            buf[*idx] = (v & 0x7F) as u8;
            *idx += 1;
        };

        // 辅助闭包：追加 32-bit float (Wire Type 5)
        let put_float = |tag: u8, val: f32, buf: &mut [u8], idx: &mut usize| {
            buf[*idx] = tag;
            *idx += 1;
            let bytes = val.to_le_bytes();
            buf[*idx..*idx + 4].copy_from_slice(&bytes);
            *idx += 4;
        };

        // 1: uint64 seq (Tag: (1 << 3) | 0 = 0x08)
        buf[idx] = 0x08;
        idx += 1;
        put_varint(self.seq, buf, &mut idx);

        // 2: uint64 timestamp_ns (Tag: (2 << 3) | 0 = 0x10)
        buf[idx] = 0x10;
        idx += 1;
        put_varint(self.timestamp_ns, buf, &mut idx);

        // 3: uint64 t_ms (Tag: (3 << 3) | 0 = 0x18)
        buf[idx] = 0x18;
        idx += 1;
        put_varint(self.t_ms, buf, &mut idx);

        // 4: float ax (Tag: (4 << 3) | 5 = 0x25)
        put_float(0x25, self.accel_g[0], buf, &mut idx);

        // 5: float ay (Tag: (5 << 3) | 5 = 0x2D)
        put_float(0x2D, self.accel_g[1], buf, &mut idx);

        // 6: float az (Tag: (6 << 3) | 5 = 0x35)
        put_float(0x35, self.accel_g[2], buf, &mut idx);

        // 7: float gx (Tag: (7 << 3) | 5 = 0x3D)
        put_float(0x3D, self.gyro_deg_s[0], buf, &mut idx);

        // 8: float gy (Tag: (8 << 3) | 5 = 0x45)
        put_float(0x45, self.gyro_deg_s[1], buf, &mut idx);

        // 9: float gz (Tag: (9 << 3) | 5 = 0x4D)
        put_float(0x4D, self.gyro_deg_s[2], buf, &mut idx);

        // 10: float temp (Tag: (10 << 3) | 5 = 0x55)
        put_float(0x55, self.temp_c, buf, &mut idx);

        // 11: float roll (Tag: (11 << 3) | 5 = 0x5D)
        put_float(0x5D, self.roll, buf, &mut idx);

        // 12: float pitch (Tag: (12 << 3) | 5 = 0x65)
        put_float(0x65, self.pitch, buf, &mut idx);

        // 13: float yaw (Tag: (13 << 3) | 5 = 0x6D)
        put_float(0x6D, self.yaw, buf, &mut idx);

        // 14: float disp1_mm (Tag: (14 << 3) | 5 = 0x75)
        put_float(0x75, self.disp1_mm, buf, &mut idx);

        // 15: float disp2_mm (Tag: (15 << 3) | 5 = 0x7D)
        put_float(0x7D, self.disp2_mm, buf, &mut idx);

        idx
    }
}

/// 扫描 SD 卡上已有的 session_XXXX 目录，自动递增生成下一个专属会话目录 (如 /sdcard/session_0001)
/// 彻底摆脱 1970 年份的困扰，纯离线环境下永远自增整洁
fn create_session_directory(base_dir: &str) -> Option<String> {
    let mut max_id: u32 = 0;

    // 扫描根目录下所有 session_ 开头的目录并解析编号
    if let Ok(entries) = std::fs::read_dir(base_dir) {
        for entry in entries.flatten() {
            if let Ok(file_name) = entry.file_name().into_string() {
                if file_name.starts_with("session_") {
                    if let Ok(num) = file_name["session_".len()..].parse::<u32>() {
                        if num > max_id {
                            max_id = num;
                        }
                    }
                }
            }
        }
    }

    let next_id = max_id + 1;
    let dir_path = format!("{}/session_{:04}", base_dir, next_id);

    match std::fs::create_dir_all(&dir_path) {
        Ok(_) => {
            info!("Created recording session directory: {}", dir_path);
            Some(dir_path)
        }
        Err(e) => {
            warn!("Failed to create directory {}: {:#}", dir_path, e);
            None
        }
    }
}

/// 在当前会话目录内创建顺序切片文件 (如 .../part_0000.mcap, .../part_0001.mcap)
/// 内嵌预编译好的 Protobuf FileDescriptorSet，PlotJuggler 打开即用
fn create_segment_file(session_dir: &str, part_index: u32) -> Option<(McapRecorder<SyncFile>, u16, String)> {
    let file_path = format!("{}/part_{:04}.mcap", session_dir, part_index);
    info!("Opening segment file [part #{:04}]: {}", part_index, file_path);
    match McapRecorder::create(&file_path) {
        Ok(mut rec) => {
            let schema_id = match rec.add_schema(
                "telemetry.SensorReading",
                "protobuf",
                TELEMETRY_DESCRIPTOR_SET,
            ) {
                Ok(id) => id,
                Err(e) => {
                    warn!("Failed to add Protobuf schema: {:#}", e);
                    return None;
                }
            };
            let channel_id = match rec.add_channel(schema_id, "/sensors/telemetry", "protobuf") {
                Ok(id) => id,
                Err(e) => {
                    warn!("Failed to add Protobuf channel: {:#}", e);
                    return None;
                }
            };

            // 关键：立即执行一次 flush，把开头的 Magic 魔数、Header、Schema、Channel
            // 物理写进 SD 卡介质，确保新建的文件立即拥有合法的文件大小（绝非 0 字节）
            let _ = rec.flush();

            info!("Segment ready -> {}", file_path);
            Some((rec, channel_id, file_path))
        }
        Err(e) => {
            warn!("Could not create segment file {}: {:#}", file_path, e);
            None
        }
    }
}

/// 采集任务线程函数 (Core 0, 高优先级 15)
/// 专门负责 100Hz 定时采样、姿态计算与数据推送，绝不触碰任何阻塞性 I/O
fn sampler_task(
    i2c_driver: I2cDriver<'static>,
    tx: SyncSender<SensorFrame>,
    running: Arc<AtomicBool>,
) {
    let i2c_bus = RefCell::new(i2c_driver);

    info!("Initializing MPU6050 6-axis IMU (0x68)...");
    let mut imu = Mpu6050::new(&i2c_bus, MPU6050_I2C_ADDR_DEFAULT);
    if let Err(e) = imu.init(
        AccelScale::Fs8G,
        GyroScale::Fs250Dps,
        DlpfConfig::Bw10Hz,
        4, // 采样率分频设为 4 -> 1000 / (1+4) = 200Hz 内部采样率，适配 100Hz 提取
    ) {
        error!("Failed to init MPU6050: {:#}", e);
        return;
    }

    if let Err(e) = imu.calibrate_gyro(100) {
        warn!("Gyro calibration warning: {:#}", e);
    }

    info!("Initializing ADS1115 ADC (0x48, A0 & A1 for Linear Displacement Sensors, 200mm)...");
    let mut ads = Ads1115::new(
        &i2c_bus,
        ADS1115_I2C_ADDR_GND,
        PgaGain::Fs4_096V, // ±4.096V 量程 (覆盖 0~3.3V)
        DataRate::Sps860,  // 860 SPS 极速采样 (单通道约 1.16ms)
        200.0,             // 传感器最大行程 200 mm
        3.3,               // 传感器供电电压 3.3 V
    );
    if let Err(e) = ads.init() {
        error!("Failed to init ADS1115: {:#}", e);
        return;
    }

    info!("[Core 0 / Sampler] Started high-priority sampling thread @ {}Hz", SAMPLE_RATE_HZ);

    let mut seq = 0u64;
    let start_time = Instant::now();
    let mut last_sample_time = Instant::now();
    let mut dropped_frames = 0u64;

    while running.load(Ordering::Relaxed) {
        let loop_start = Instant::now();
        let dt_s = loop_start.duration_since(last_sample_time).as_secs_f32();
        last_sample_time = loop_start;

        // 1. 读取 MPU6050 并更新互补滤波姿态
        match imu.read_and_update_attitude(dt_s) {
            Ok((data, attitude)) => {
                let t_ms = start_time.elapsed().as_millis() as u64;

                // 2. 读取 ADS1115 两个 200mm 线性位移传感器 (A0, A1)
                let (disp1_mm, disp2_mm) = match ads.read_displacements() {
                    Ok(d) => d,
                    Err(e) => {
                        warn!("ADS1115 read error: {:#}", e);
                        (0.0, 0.0)
                    }
                };

                let timestamp_ns = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .unwrap_or_default()
                    .as_nanos() as u64;

                let frame = SensorFrame {
                    seq,
                    timestamp_ns,
                    t_ms,
                    accel_g: data.accel_g,
                    gyro_deg_s: data.gyro_deg_s,
                    temp_c: data.temp_c,
                    roll: attitude.roll,
                    pitch: attitude.pitch,
                    yaw: attitude.yaw,
                    disp1_mm,
                    disp2_mm,
                };

                // 3. 非阻塞推送到无锁缓冲队列
                match tx.try_send(frame) {
                    Ok(()) => {}
                    Err(TrySendError::Full(_)) => {
                        dropped_frames += 1;
                        if dropped_frames % 100 == 1 {
                            warn!(
                                "[Core 0 / Sampler] Buffer full, dropped frame (total drops: {})",
                                dropped_frames
                            );
                        }
                    }
                    Err(TrySendError::Disconnected(_)) => {
                        info!("[Core 0 / Sampler] Consumer channel disconnected, terminating sampler.");
                        break;
                    }
                }

                seq = seq.wrapping_add(1);
            }
            Err(e) => {
                error!("Failed to read MPU6050: {:#}", e);
            }
        }

        // 维持 100Hz (10ms) 精确采样周期
        let elapsed = loop_start.elapsed();
        if elapsed < SAMPLE_INTERVAL {
            std::thread::sleep(SAMPLE_INTERVAL - elapsed);
        }
    }

    info!(
        "[Core 0 / Sampler] Finished sampling. Total frames captured: {}, dropped: {}",
        seq, dropped_frames
    );
}

/// 消费与落盘线程函数 (Core 1, 普通优先级 5)
/// 支持通过 Web 网页端随时开始录制、自动切卷、停止录制并安全写入 Footer
fn logger_task(
    rx: Receiver<SensorFrame>,
    record_ctrl: Arc<Mutex<RecordControl>>,
    has_sd_card: bool,
) {
    info!("[Core 1 / Logger] Started Protobuf recording thread (Standby by default)");

    let mut processed_frames = 0u64;
    let mut encode_buf = [0u8; 96];
    let mut active_session_dir: Option<String> = None;
    let mut mcap_recorder: Option<(McapRecorder<SyncFile>, u16, String)> = None;
    let mut part_index = 0u32;
    let mut session_frame_count = 0u64;

    while let Ok(frame) = rx.recv() {
        processed_frames += 1;

        // 1. 检查来自 Web 网页端的控制指令 (开始/停止)
        {
            let mut ctrl = record_ctrl.lock().unwrap();

            // Web 请求启动新会话录制
            if ctrl.request == Some(true) {
                if has_sd_card && mcap_recorder.is_none() {
                    if let Some(dir) = create_session_directory("/sdcard") {
                        part_index = 0;
                        session_frame_count = 0;
                        mcap_recorder = create_segment_file(&dir, part_index);
                        ctrl.current_session = dir.split('/').last().unwrap_or("").to_string();
                        ctrl.current_part = part_index;
                        ctrl.is_recording = true;
                        active_session_dir = Some(dir);
                        info!("Session started via Web: {}", ctrl.current_session);
                    } else {
                        warn!("Cannot start session: failed to create session directory");
                    }
                }
                ctrl.request = None;
            }
            // Web 请求停止当前会话录制
            else if ctrl.request == Some(false) {
                if let Some((mut rec, _, path)) = mcap_recorder.take() {
                    info!("Web requested stop: finalizing {} (writing footer)...", path);
                    if let Err(e) = rec.finish() {
                        error!("Failed to write MCAP footer: {:#}", e);
                    } else {
                        info!("Session finalized successfully with Footer.");
                    }
                }
                ctrl.is_recording = false;
                ctrl.request = None;
                active_session_dir = None;
            }

            // 更新帧数和切片信息供 Web 端状态轮询
            if ctrl.is_recording {
                ctrl.frames_recorded = session_frame_count;
                ctrl.current_part = part_index;
            }
        }

        // 2. 如果正在录制，将数据帧编码为 Protobuf 并写入 SD 卡
        if let Some((ref mut rec, ch_id, _)) = mcap_recorder {
            session_frame_count += 1;
            let encoded_len = frame.encode_protobuf(&mut encode_buf);

            if let Err(e) = rec.write_message(ch_id, frame.timestamp_ns, &encode_buf[..encoded_len]) {
                error!("MCAP write error: {:#}", e);
            } else if session_frame_count % LOG_INTERVAL_FRAMES == 0 {
                // 每秒强制执行一次 flush (内含 SyncFile::sync_all)，
                // 确保 FATFS 簇表和文件大小立即物理落盘，拒绝 0 字节！
                let _ = rec.flush();
            }

            // 自动分段保护：录满 6000 帧 (1分钟) 自动封口写入 Footer 并开启下一段顺序切片
            if session_frame_count > 0 && session_frame_count % SEGMENT_FRAMES == 0 {
                if let Some((mut old_rec, _, old_path)) = mcap_recorder.take() {
                    info!("Segment finished, finalizing {} (writing footer)...", old_path);
                    let _ = old_rec.finish();
                    info!("Segment {} completed with Footer.", old_path);

                    if let Some(ref dir) = active_session_dir {
                        part_index += 1;
                        mcap_recorder = create_segment_file(dir, part_index);
                    }
                }
            }
        }

        // 3. 仅每 1 秒 (100 帧) 在终端打印一次纯状态摘要 (完全关闭高频串口流)
        if frame.seq % LOG_INTERVAL_FRAMES == 0 {
            let is_rec = mcap_recorder.is_some();
            info!(
                "[100Hz {}] Seq:{:06} | R:{:+.1}° P:{:+.1}° | D1:{:5.1}mm D2:{:5.1}mm | {:.1}°C",
                if is_rec { "REC" } else { "IDLE" },
                frame.seq,
                frame.roll,
                frame.pitch,
                frame.disp1_mm,
                frame.disp2_mm,
                frame.temp_c
            );
        }
    }

    // 4. 退出程序时的最终安全收尾：将当前切片的 Footer 完整写入
    if let Some((mut rec, _, path)) = mcap_recorder.take() {
        info!("Shutting down, finalizing active segment {}...", path);
        let _ = rec.finish();
        info!("Segment {} finalized with Footer.", path);
    }

    info!("[Core 1 / Logger] Total frames processed: {}", processed_frames);
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    EspLogger::initialize_default();

    info!("==================================================");
    info!("Starting Monad ESP32-S3 Protobuf Binary Telemetry");
    info!("Sampling Rate : {} Hz (10 ms period)", SAMPLE_RATE_HZ);
    info!("Data Format   : Google Protobuf (telemetry.SensorReading)");
    info!("Storage Mode  : Pure Incremental Session Directory (session_xxxx)");
    info!("UART Telemetry: OFF (High Performance Mode)");
    info!("==================================================");

    let peripherals = Peripherals::take()?;

    // ==========================================
    // 0. 初始化系统事件循环、NVS 与 WiFi Web 服务器
    // ==========================================
    let sys_loop = EspSystemEventLoop::take()?;
    let nvs_partition = EspDefaultNvsPartition::take()?;

    // 检查并初始化用户凭据存储 (NVS 空间)
    let auth_store = AuthStore::new(nvs_partition.clone())?;
    let initial_password = auth_store.get_password();
    let auth_shared = Arc::new(Mutex::new(auth_store));

    // 启动 WiFi SoftAP (初次无密码开放模式，用户在 Web 注册密码后自动更新为 WPA2)
    let wifi = match init_wifi_ap(
        peripherals.modem,
        sys_loop,
        nvs_partition,
        initial_password.as_deref(),
    ) {
        Ok(w) => Some(w),
        Err(e) => {
            warn!("Failed to start WiFi SoftAP: {:#}", e);
            None
        }
    };
    let wifi_shared = Arc::new(Mutex::new(wifi));

    // 录制状态控制器 (在 Web 端与后台落盘线程之间共享)
    let record_ctrl = Arc::new(Mutex::new(RecordControl::default()));

    // 启动嵌入式 Web 文件服务器 (监听 80 端口，提供注册、多语言切换、启停控制和 SD 卡切片下载)
    let _web_server = match start_web_server(auth_shared, wifi_shared, record_ctrl.clone()) {
        Ok(server) => Some(server),
        Err(e) => {
            warn!("Failed to start Web server: {:#}", e);
            None
        }
    };

    // ==========================================
    // 1. 初始化硬件外设 (I2C 总线与引脚)
    // SCL: GPIO1, SDA: GPIO14, ALRT: GPIO48
    // ==========================================
    info!("Initializing shared I2C bus on SCL=GPIO1, SDA=GPIO14...");
    let i2c_config = I2cConfig::new()
        .baudrate(400.kHz().into())
        .sda_enable_pullup(true)
        .scl_enable_pullup(true);

    let i2c_driver = I2cDriver::new(
        peripherals.i2c0,
        peripherals.pins.gpio14, // SDA
        peripherals.pins.gpio1,  // SCL
        &i2c_config,
    )?;

    // 配置 GPIO48 为输入上拉 (ADS1115 ALRT/RDY 为开漏输出)
    let _alrt_pin = esp_idf_svc::hal::gpio::PinDriver::input(
        peripherals.pins.gpio48,
        esp_idf_svc::hal::gpio::Pull::Up,
    )
    .ok();

    // ==========================================
    // 2. 初始化 SD 卡与创建会话专属文件夹
    // ==========================================
    let _mount = match SdCard::new(
        peripherals.sdmmc1,
        peripherals.pins.gpio38,
        peripherals.pins.gpio39,
        peripherals.pins.gpio40,
    ) {
        Ok(sd) => match sd.mount("/sdcard") {
            Ok(m) => {
                info!("SD card mounted successfully at /sdcard");
                Some(m)
            }
            Err(e) => {
                warn!("SD card mount failed (recording disabled): {:#}", e);
                None
            }
        },
        Err(e) => {
            warn!("SD card driver failed (recording disabled): {:#}", e);
            None
        }
    };

    let has_sd_card = _mount.is_some();

    // ==========================================
    // 3. 建立“生产者-消费者”多线程解耦架构
    // ==========================================
    let (tx, rx) = sync_channel::<SensorFrame>(QUEUE_CAPACITY);
    let running = Arc::new(AtomicBool::new(true));

    // 后台控制台监听任务 (输入任意键/回车/上位机发送 q 时优雅退出)
    let running_listener = running.clone();
    let _cmd_listener = std::thread::Builder::new()
        .name("cmd_rx".to_string())
        .stack_size(4096)
        .spawn(move || {
            use std::io::Read;
            let mut stdin = std::io::stdin();
            let mut buf = [0u8; 8];
            while running_listener.load(Ordering::Relaxed) {
                if let Ok(n) = stdin.read(&mut buf) {
                    if n > 0 {
                        info!("Received stop signal from console. Safely finalizing recording...");
                        running_listener.store(false, Ordering::Relaxed);
                        break;
                    }
                }
                std::thread::sleep(Duration::from_millis(50));
            }
        })?;

    // 启动 Core 1: 消费与落盘线程 (分配 24KB 栈，彻底消灭 SDMMC/FATFS 驱动栈溢出)
    let consumer_cfg = ThreadSpawnConfiguration {
        name: Some(CStr::from_bytes_with_nul(b"logger\0").unwrap()),
        stack_size: 24576,
        priority: 5,
        pin_to_core: Some(Core::Core1),
        ..Default::default()
    };
    consumer_cfg.set()?;
    let logger_record_ctrl = record_ctrl.clone();
    let logger_handle = std::thread::spawn(move || {
        logger_task(rx, logger_record_ctrl, has_sd_card);
    });

    // 启动 Core 0: 高优先级采样线程 (拥有 I2C 总线并完成传感器硬实时采样，分配 10KB 栈)
    let producer_cfg = ThreadSpawnConfiguration {
        name: Some(CStr::from_bytes_with_nul(b"sampler\0").unwrap()),
        stack_size: 10240,
        priority: 15,
        pin_to_core: Some(Core::Core0),
        ..Default::default()
    };
    producer_cfg.set()?;
    let sampler_running = running.clone();
    let sampler_handle = std::thread::spawn(move || {
        sampler_task(i2c_driver, tx, sampler_running);
    });

    info!("==================================================");
    info!("Dual-core Protobuf telemetry active @ {}Hz", SAMPLE_RATE_HZ);
    info!("Recording into incremental session folder on SD card.");
    info!("Press Enter or send 'q' in serial console to stop & write MCAP footer.");
    info!("==================================================");

    // 主线程等待两工作线程完成
    let _ = sampler_handle.join();
    let _ = logger_handle.join();

    info!("All dual-core tasks completed cleanly. Exiting application.");
    Ok(())
}
