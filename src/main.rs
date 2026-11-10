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
use web::{
    init_wifi_ap, ActivityTracker, AuthStore, RecordControl, WifiManager, WIFI_START_ON_BOOT,
    WIFI_TIMEOUT_SECS,
};

/// 采样与系统时序配置
pub const SAMPLE_RATE_HZ: u32 = 500; // 500 Hz 硬件中断触发极速硬实时采样
pub const SAMPLE_INTERVAL: Duration = Duration::from_micros(2000); // 2.0 ms (2000 µs) 周期
pub const QUEUE_CAPACITY: usize = 1024; // 队列容量 (在 500Hz 下提供 2.05 秒抗物理抖动缓冲)
pub const LOG_INTERVAL_FRAMES: u64 = 500; // 每 500 帧 (1 秒) 输出一次摘要日志
pub const FLUSH_INTERVAL_FRAMES: u64 = 1500; // 每 1500 帧 (3 秒) 物理落盘一次，消除高频 f_sync 带来的 SD 卡硬件卡顿
pub const SEGMENT_FRAMES: u64 = 30000; // 每 30000 帧 (1 分钟) 自动切卷一次并写入 Footer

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
fn create_session_directory(base_dir: &str) -> Option<String> {
    let max_id = std::fs::read_dir(base_dir)
        .ok()?
        .flatten()
        .filter_map(|entry| {
            let file_name = entry.file_name().into_string().ok()?;
            let num_str = file_name.strip_prefix("session_")?;
            num_str.parse::<u32>().ok()
        })
        .max();

    let next_id = max_id.unwrap_or(0) + 1;
    let dir_path = format!("{}/session_{:04}", base_dir, next_id);

    match std::fs::create_dir_all(&dir_path) {
        Ok(_) => {
            info!("Successfully created session directory on SD: {}", dir_path);
            Some(dir_path)
        }
        Err(e) => {
            error!("Failed to physically create directory {}: {:#}", dir_path, e);
            None
        }
    }
}

/// 在当前会话目录内创建顺序切片文件 (如 .../part_0000.mcap, .../part_0001.mcap)
/// 内嵌预编译好的 Protobuf FileDescriptorSet，PlotJuggler 打开即用
fn create_segment_file(session_dir: &str, part_index: u32) -> Option<(McapRecorder<SyncFile>, u16, String)> {
    // 防御性确保会话目录物理存在
    if let Err(e) = std::fs::create_dir_all(session_dir) {
        warn!("Ensuring session dir failed for {}: {:#}", session_dir, e);
    }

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
/// 采集任务线程函数 (Core 0, 高优先级 15)
/// 由 MPU6050 GPIO41 硬件中断驱动 (500Hz)，完成传感器硬实时采样与数据推送，绝不触碰任何阻塞性 I/O
fn sampler_task(
    i2c_driver: I2cDriver<'static>,
    int_gpio: esp_idf_svc::hal::gpio::Gpio41,
    tx: SyncSender<SensorFrame>,
    running: Arc<AtomicBool>,
) {
    let i2c_bus = RefCell::new(i2c_driver);

    // 1. 初始化 GPIO41 为下拉输入 (MPU6050 INT 为高电平有效)
    let mut int_pin = match esp_idf_svc::hal::gpio::PinDriver::input(
        int_gpio,
        esp_idf_svc::hal::gpio::Pull::Down,
    ) {
        Ok(p) => p,
        Err(e) => {
            error!("Failed to initialize GPIO41 as input: {:#}", e);
            return;
        }
    };
    if let Err(e) = int_pin.set_interrupt_type(esp_idf_svc::hal::gpio::InterruptType::PosEdge) {
        error!("Failed to set PosEdge interrupt on GPIO41: {:#}", e);
        return;
    }

    info!("Initializing MPU6050 6-axis IMU (0x68)...");
    let mut imu = Mpu6050::new(&i2c_bus, MPU6050_I2C_ADDR_DEFAULT);
    if let Err(e) = imu.init(
        AccelScale::Fs8G,
        GyroScale::Fs250Dps,
        DlpfConfig::Bw94Hz, // 94Hz 带宽，延迟仅 2.8ms，抗振动强
        1, // 采样率分频设为 1 -> 1000 / (1+1) = 500Hz 中断触发率
    ) {
        error!("Failed to init MPU6050: {:#}", e);
        return;
    }

    if let Err(e) = imu.calibrate_gyro(100) {
        warn!("Gyro calibration warning: {:#}", e);
    }

    // 启用 MPU6050 数据就绪硬件中断
    if let Err(e) = imu.enable_data_ready_interrupt() {
        error!("Failed to enable MPU6050 INT: {:#}", e);
        return;
    }

    // 2. 初始化任务通知机制 (通过 FreeRTOS Task Notification 接收 ISR 唤醒)
    let notification = esp_idf_svc::hal::task::notification::Notification::new();
    let notifier = notification.notifier();

    // SAFETY: Notifier 包含内部原子指针，可在 ISR 中安全向 sampler_task 触发任务通知并触发立即调度
    unsafe {
        if let Err(e) = int_pin.subscribe(move || {
            let _ = notifier.notify_and_yield(core::num::NonZeroU32::new(1).unwrap());
        }) {
            error!("Failed to subscribe GPIO41 interrupt: {:#}", e);
            return;
        }
    }
    let _ = int_pin.enable_interrupt();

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

    // 预触发 ADS1115 启动首次转换流水线
    let _ = ads.trigger_conversion(ads1115::Channel::Ain0);
    let mut ads_step = 0u8;
    let mut last_disp1 = 0.0f32;
    let mut last_disp2 = 0.0f32;

    info!("[Core 0 / Sampler] Started INT-driven sampling thread on GPIO41 @ {}Hz", SAMPLE_RATE_HZ);

    let mut seq = 0u64;
    let start_time = Instant::now();
    let mut last_sample_time = Instant::now();
    let mut dropped_frames = 0u64;

    while running.load(Ordering::Relaxed) {
        // 阻塞等待来自 MPU6050 (GPIO41) 的硬件中断通知 (带 10ms 超时保护防止失步)
        if notification.wait(10).is_none() {
            let _ = int_pin.enable_interrupt();
            continue;
        }

        let loop_start = Instant::now();
        let dt_s = loop_start.duration_since(last_sample_time).as_secs_f32();
        last_sample_time = loop_start;

        // 1. 读取 MPU6050 并更新互补滤波姿态 (I2C 读操作自动清除 MPU6050 的 INT 引脚高电平)
        match imu.read_and_update_attitude(dt_s) {
            Ok((data, attitude)) => {
                // 重新使能 GPIO41 上升沿中断，等待下一次 500Hz 硬件中断
                let _ = int_pin.enable_interrupt();

                let t_ms = start_time.elapsed().as_millis() as u64;

                // 2. 极速无等待交替采集 ADS1115 两个位移传感器 (总耗时 < 150µs)
                let (disp1_mm, disp2_mm) = ads.poll_alternating_displacements(
                    &mut ads_step,
                    &mut last_disp1,
                    &mut last_disp2,
                );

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
                let _ = int_pin.enable_interrupt();
                error!("Failed to read MPU6050: {:#}", e);
            }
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

        // 1. 定期检查来自 Web 网页端的控制指令 (每 20 帧即 50ms 检查一次，消除每帧加锁带来的严重互斥争用)
        if processed_frames % 20 == 0 {
            if let Ok(mut ctrl) = record_ctrl.try_lock() {
                // Web 请求启动新会话录制
                if ctrl.request == Some(true) {
                    if has_sd_card && mcap_recorder.is_none() {
                        if let Some(dir) = create_session_directory("/sdcard") {
                            part_index = 0;
                            session_frame_count = 0;
                            mcap_recorder = create_segment_file(&dir, part_index);
                            if mcap_recorder.is_some() {
                                ctrl.current_session = dir.split('/').last().unwrap_or("").to_string();
                                ctrl.current_part = part_index;
                                ctrl.is_recording = true;
                                active_session_dir = Some(dir);
                                info!("Session started via Web: {}", ctrl.current_session);
                            } else {
                                error!("Cannot start session: failed to create initial segment file");
                                ctrl.is_recording = false;
                            }
                        } else {
                            warn!("Cannot start session: failed to create session directory");
                            ctrl.is_recording = false;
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
        }

        // 2. 如果正在录制，将数据帧编码为 Protobuf 并写入 SD 卡
        if let Some((ref mut rec, ch_id, _)) = mcap_recorder {
            session_frame_count += 1;
            let encoded_len = frame.encode_protobuf(&mut encode_buf);

            if let Err(e) = rec.write_message(ch_id, frame.timestamp_ns, &encode_buf[..encoded_len]) {
                error!("MCAP write error: {:#}", e);
            } else if session_frame_count % FLUSH_INTERVAL_FRAMES == 0 {
                // 每 3 秒 (1200 帧) 物理落盘一次 (内含 SyncFile::sync_all)，
                // 确保 FATFS 簇表和文件大小物理落盘，避免高频 f_sync 导致 SD 卡闪存写入停顿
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

        // 3. 仅每 1 秒 (500 帧) 在终端打印一次纯状态摘要 (完全关闭高频串口流)
        if frame.seq % LOG_INTERVAL_FRAMES == 0 {
            let is_rec = mcap_recorder.is_some();
            info!(
                "[500Hz {}] Seq:{:06} | R:{:+.1}° P:{:+.1}° | D1:{:5.1}mm D2:{:5.1}mm | {:.1}°C",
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
    info!("Sampling Rate : {} Hz (2.0 ms INT-driven on GPIO41)", SAMPLE_RATE_HZ);
    info!("Data Format   : Google Protobuf (telemetry.SensorReading)");
    info!("Storage Mode  : Pure Incremental Session Directory (session_xxxx)");
    info!("UART Telemetry: OFF (High Performance Mode)");
    info!("==================================================");

    let peripherals = Peripherals::take()?;

    // ==========================================
    // 0. 初始化系统事件循环、NVS 与 WiFi 节能管理器
    // ==========================================
    let sys_loop = EspSystemEventLoop::take()?;
    let nvs_partition = EspDefaultNvsPartition::take()?;

    // 检查并初始化用户凭据存储 (NVS 空间)
    let auth_store = AuthStore::new(nvs_partition.clone())?;
    let initial_password = auth_store.get_password();
    let auth_shared = Arc::new(Mutex::new(auth_store));

    // 初始化 WiFi 底层驱动 (按需激活模式)
    let wifi = init_wifi_ap(
        peripherals.modem,
        sys_loop,
        nvs_partition,
        initial_password.as_deref(),
    )?;

    // 录制状态控制器 (在 Web 端与后台落盘线程之间共享)
    let record_ctrl = Arc::new(Mutex::new(RecordControl::default()));

    // 创建活动跟踪器 (用于 Web 端与 WiFi 监控线程之间的轻量原子同步)
    let tracker = ActivityTracker::new();

    // 配置 GPIO0 (板载 BOOT 键) 为带上拉输入
    let boot_pin = esp_idf_svc::hal::gpio::PinDriver::input(
        peripherals.pins.gpio0,
        esp_idf_svc::hal::gpio::Pull::Up,
    )?;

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

    // 启动后台 WiFi 节能与 BOOT 按键监控任务 (独占管理 WifiManager 生命周期)
    let wifi_monitor_running = running.clone();
    let wifi_record_ctrl = record_ctrl.clone();
    let wifi_monitor_handle = std::thread::Builder::new()
        .name("wifi_mon".to_string())
        .stack_size(4096)
        .spawn(move || {
            let mut pressed_ticks: u32 = 0;
            let mut tick_counter: u32 = 0;

            let mut wifi_mgr = WifiManager::new(
                wifi,
                auth_shared,
                wifi_record_ctrl,
                tracker,
                WIFI_TIMEOUT_SECS,
            );

            // 根据配置决定开机是否立即启动 WiFi (启动后开始 60 秒无操作倒计时)
            if WIFI_START_ON_BOOT {
                if let Err(e) = wifi_mgr.start() {
                    warn!("Initial WiFi AP start failed: {:#}", e);
                }
            }

            while wifi_monitor_running.load(Ordering::Relaxed) {
                // 1. 每 25ms 轮询检测 GPIO0 (板载 BOOT 键)
                if boot_pin.is_low() {
                    pressed_ticks = pressed_ticks.saturating_add(1);
                } else {
                    // 按键释放时判断按压时长 (50ms ~ 3s 为有效单次点击)
                    if pressed_ticks >= 2 && pressed_ticks <= 120 {
                        info!("🔘 [Button] BOOT button (GPIO0) clicked! Toggling WiFi AP state...");
                        if let Err(e) = wifi_mgr.toggle() {
                            warn!("Failed to toggle WiFi AP: {:#}", e);
                        }
                    }
                    pressed_ticks = 0;
                }

                // 2. 每 500ms (20 个 tick) 检查一次活动超时与关闭请求
                tick_counter = tick_counter.wrapping_add(1);
                if tick_counter % 20 == 0 {
                    if let Err(e) = wifi_mgr.check_and_handle() {
                        warn!("Error handling WiFi manager timeout: {:#}", e);
                    }
                }

                std::thread::sleep(Duration::from_millis(25));
            }

            // 线程退出时确保 WiFi AP 射频安全切断
            let _ = wifi_mgr.stop();
        })?;

    // 启动 Core 1: 消费与落盘线程 (分配 24KB 栈，优先级提升至 10 以高优先级消耗数据队列)
    let consumer_cfg = ThreadSpawnConfiguration {
        name: Some(CStr::from_bytes_with_nul(b"logger\0").unwrap()),
        stack_size: 24576,
        priority: 10,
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
    let sampler_gpio41 = peripherals.pins.gpio41;
    let sampler_handle = std::thread::spawn(move || {
        sampler_task(i2c_driver, sampler_gpio41, tx, sampler_running);
    });

    info!("==================================================");
    info!("Dual-core Protobuf telemetry active @ {}Hz", SAMPLE_RATE_HZ);
    info!("Recording into incremental session folder on SD card.");
    info!("Press Enter or send 'q' in serial console to stop & write MCAP footer.");
    info!("==================================================");

    // 主线程等待各工作线程完成
    let _ = sampler_handle.join();
    let _ = logger_handle.join();
    let _ = wifi_monitor_handle.join();

    info!("All dual-core tasks completed cleanly. Exiting application.");
    Ok(())
}
