#![allow(unknown_lints)]
#![allow(unexpected_cfgs)]

use std::cell::RefCell;
use std::ffi::CStr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, RecvTimeoutError, SyncSender, TrySendError};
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
mod ble_config;
mod button;
mod mcap;
mod mdns;
mod mpu6050;
mod sdcard;
mod web;

use ads1115::{Ads1115, DataRate, PgaGain, ADS1115_I2C_ADDR_GND};
use ble_config::BleConfigServer;
use mcap::{McapRecorder, SyncFile};
use mpu6050::{AccelScale, DlpfConfig, GyroScale, Mpu6050, MPU6050_I2C_ADDR_DEFAULT};
use sdcard::SdCard;
use web::{
    init_wifi, ActivityTracker, AuthStore, RecordControl, WifiManager,
    WIFI_TIMEOUT_SECS,
};

/// 采样与系统时序配置
pub const SAMPLE_RATE_HZ: u32 = 500; // 500 Hz 硬件中断触发极速硬实时采样
pub const SAMPLE_INTERVAL: Duration = Duration::from_micros(2000); // 2.0 ms (2000 µs) 周期
pub const QUEUE_CAPACITY: usize = 512; // 队列容量 (在 500Hz 下提供 1.02 秒抗物理抖动缓冲，立省 32KB 片上堆内存)
pub const LOG_INTERVAL_FRAMES: u64 = 500; // 每 500 帧 (1 秒) 输出一次摘要日志
pub const FLUSH_INTERVAL_FRAMES: u64 = 1500; // 每 1500 帧 (3 秒) 物理落盘一次，消除高频 f_sync 带来的 SD 卡硬件卡顿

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

/// 扫描 SD 卡上已有的 session_XXXX.mcap 文件，自动递增生成下一个会话文件 (如 /sdcard/session_0001.mcap)，
/// 并在其中内嵌预编译好的 Protobuf FileDescriptorSet，PlotJuggler 打开即用
fn create_session_file(base_dir: &str) -> Option<(McapRecorder<SyncFile>, u16, String)> {
    let max_id = std::fs::read_dir(base_dir)
        .ok()?
        .flatten()
        .filter_map(|entry| {
            let file_name = entry.file_name().into_string().ok()?;
            let num_str = file_name.strip_prefix("session_")?.strip_suffix(".mcap")?;
            num_str.parse::<u32>().ok()
        })
        .max();

    let next_id = max_id.unwrap_or(0).checked_add(1)?;
    let file_path = format!("{}/session_{:04}.mcap", base_dir, next_id);
    info!("Opening session file: {}", file_path);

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

            info!("Session file ready -> {}", file_path);
            Some((rec, channel_id, file_path))
        }
        Err(e) => {
            warn!("Could not create session file {}: {:#}", file_path, e);
            None
        }
    }
}

/// 采集任务线程函数 (Core 0, 高优先级 15)
/// 由 MPU6050 GPIO41 硬件中断驱动 (500Hz)，完成传感器硬实时采样与数据推送，绝不触碰任何阻塞性 I/O
fn sampler_task(
    i2c_driver: I2cDriver<'static>,
    int_gpio: esp_idf_svc::hal::gpio::Gpio41,
    tx: SyncSender<SensorFrame>,
    running: Arc<AtomicBool>,
    sampling_enabled: Arc<AtomicBool>,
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

    // 稳定延时 50ms，等待 MPU6050 内部模拟电路与前置采样流水线完全就绪
    std::thread::sleep(Duration::from_millis(50));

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
    let mut was_sampling_enabled = sampling_enabled.load(Ordering::Relaxed);

    // 预读一次 MPU6050，清除上电初始化阶段可能已触发并挂起的历史中断状态
    let _ = imu.read();
    if !was_sampling_enabled {
        let _ = int_pin.disable_interrupt();
        info!("[Core 0 / Sampler] Sampling idle until recording starts");
    }

    while running.load(Ordering::Relaxed) {
        let is_sampling_enabled = sampling_enabled.load(Ordering::Relaxed);
        if !is_sampling_enabled {
            if was_sampling_enabled {
                let _ = int_pin.disable_interrupt();
                info!("[Core 0 / Sampler] Sampling paused (no active recording session)");
            }
            was_sampling_enabled = false;
            std::thread::sleep(Duration::from_millis(100));
            continue;
        }

        if !was_sampling_enabled {
            // Resume sampling: reset timing to avoid a large dt spike after idle pause.
            last_sample_time = Instant::now();
            let _ = imu.read(); // Clear any pending data-ready state before re-enabling INT.
            let _ = notification.wait(1);
            let _ = int_pin.enable_interrupt();
            was_sampling_enabled = true;
            info!("[Core 0 / Sampler] Sampling resumed for active recording session");
        }

        // 等待来自 MPU6050 (GPIO41) 的硬件中断通知 (带 10ms 超时防死锁兜底)
        let is_timeout = notification.wait(10).is_none();
        // 无论是由中断唤醒还是超时兜底唤醒，立即重新使能 GPIO41 中断
        let _ = int_pin.enable_interrupt();

        if is_timeout && seq % 500 == 1 {
            warn!("[Core 0 / Sampler] GPIO41 INT timeout (10ms); fallback reading active");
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
/// 支持通过 Web 网页端随时开始录制、停止录制并安全写入 Footer
fn logger_task(
    rx: Receiver<SensorFrame>,
    record_ctrl: Arc<Mutex<RecordControl>>,
    has_sd_card: bool,
    sampling_enabled: Arc<AtomicBool>,
) {
    info!("[Core 1 / Logger] Started Protobuf recording thread (Standby by default)");

    let mut processed_frames = 0u64;
    let mut encode_buf = [0u8; 96];
    let mut mcap_recorder: Option<(McapRecorder<SyncFile>, u16, String)> = None;
    let mut session_frame_count = 0u64;

    let mut check_ctrl_timer = Instant::now();

    loop {
        let mut check_ctrl = false;
        let frame_opt = match rx.recv_timeout(Duration::from_millis(20)) {
            Ok(frame) => {
                processed_frames += 1;
                if processed_frames % 20 == 0 || check_ctrl_timer.elapsed() >= Duration::from_millis(50) {
                    check_ctrl = true;
                    check_ctrl_timer = Instant::now();
                }
                Some(frame)
            }
            Err(RecvTimeoutError::Timeout) => {
                check_ctrl = true;
                check_ctrl_timer = Instant::now();
                None
            }
            Err(RecvTimeoutError::Disconnected) => {
                info!("[Core 1 / Logger] Channel disconnected, terminating logger.");
                break;
            }
        };

        // 1. 定期或在超时时检查来自 Web/按键的控制指令 (解除对数据帧流入的硬依赖)
        if check_ctrl {
            if let Ok(mut ctrl) = record_ctrl.try_lock() {
                // 请求启动新会话录制
                if ctrl.request == Some(true) {
                    if !has_sd_card {
                        error!("Cannot start recording: SD card is not mounted or failed!");
                        ctrl.is_recording = false;
                        sampling_enabled.store(false, Ordering::Relaxed);
                    } else if mcap_recorder.is_none() {
                        session_frame_count = 0;
                        mcap_recorder = create_session_file("/sdcard");
                        if let Some((_, _, ref path)) = mcap_recorder {
                            ctrl.current_session =
                                path.rsplit('/').next().unwrap_or("").to_string();
                            ctrl.frames_recorded = 0;
                            ctrl.is_recording = true;
                            sampling_enabled.store(true, Ordering::Relaxed);
                            info!("Session started: {}", ctrl.current_session);
                        } else {
                            error!("Cannot start session: failed to create MCAP file");
                            ctrl.is_recording = false;
                            sampling_enabled.store(false, Ordering::Relaxed);
                        }
                    }
                    ctrl.request = None;
                }
                // 请求停止当前会话录制
                else if ctrl.request == Some(false) {
                    sampling_enabled.store(false, Ordering::Relaxed);
                    if let Some((mut rec, ch_id, path)) = mcap_recorder.take() {
                        // Give sampler time to observe pause, then drain queued frames.
                        std::thread::sleep(Duration::from_millis(120));
                        while let Ok(frame) = rx.try_recv() {
                            processed_frames += 1;
                            session_frame_count += 1;
                            let encoded_len = frame.encode_protobuf(&mut encode_buf);
                            if let Err(e) =
                                rec.write_message(ch_id, frame.timestamp_ns, &encode_buf[..encoded_len])
                            {
                                error!("MCAP write error while draining queue: {:#}", e);
                                break;
                            }
                        }
                        info!(
                            "Stop requested: finalizing {} ({} frames, writing footer)...",
                            path, session_frame_count
                        );
                        if let Err(e) = rec.finish() {
                            error!("Failed to write MCAP footer: {:#}", e);
                        } else {
                            info!("Session finalized successfully with Footer.");
                        }
                    }
                    ctrl.is_recording = false;
                    ctrl.frames_recorded = session_frame_count;
                    ctrl.request = None;
                }

                // 更新帧数供 Web 端状态轮询
                if ctrl.is_recording {
                    ctrl.frames_recorded = session_frame_count;
                }
            }
        }

        // 2. 如果收到数据帧且正在录制，将数据帧编码为 Protobuf 并写入 SD 卡
        if let Some(frame) = frame_opt {
            if let Some((ref mut rec, ch_id, _)) = mcap_recorder {
                session_frame_count += 1;
                let encoded_len = frame.encode_protobuf(&mut encode_buf);

                if let Err(e) =
                    rec.write_message(ch_id, frame.timestamp_ns, &encode_buf[..encoded_len])
                {
                    error!("MCAP write error: {:#}", e);
                } else if session_frame_count % FLUSH_INTERVAL_FRAMES == 0 {
                    // 每 3 秒 (1500 帧) 物理落盘一次 (内含 SyncFile::sync_all)，
                    // 确保 FATFS 簇表和文件大小物理落盘，避免高频 f_sync 导致 SD 卡闪存写入停顿
                    let _ = rec.flush();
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
    }

    // 4. 退出程序时的最终安全收尾：将当前会话文件的 Footer 完整写入
    sampling_enabled.store(false, Ordering::Relaxed);
    if let Some((mut rec, _, path)) = mcap_recorder.take() {
        info!("Shutting down, finalizing session file {}...", path);
        let _ = rec.finish();
        info!("Session file {} finalized with Footer.", path);
    }

    info!("[Core 1 / Logger] Total frames processed: {}", processed_frames);
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    EspLogger::initialize_default();

    // ==========================================
    // 0. 初始化系统事件循环、NVS 与设备身份
    // ==========================================
    let sys_loop = EspSystemEventLoop::take()?;
    let nvs_partition = EspDefaultNvsPartition::take()?;

    let (auth_store, dev_id_generated) = AuthStore::new(nvs_partition.clone())?;
    let device_id = auth_store.device_id().to_string();
    let ble_device_name = format!("Monad-Ble-{}", device_id);
    let mdns_hostname = format!("monad-{}", device_id);
    let mdns_domain = format!("{}.local", mdns_hostname);
    let auth_shared = Arc::new(Mutex::new(auth_store));

    if dev_id_generated {
        info!(
            "Device ID was missing. Generated '{}' and stored in NVS; restarting to apply identity.",
            device_id
        );
        std::thread::sleep(Duration::from_millis(300));
        unsafe {
            esp_idf_svc::sys::esp_restart();
        }
        #[allow(unreachable_code)]
        loop {
            std::thread::sleep(Duration::from_secs(1));
        }
    }

    info!("==================================================");
    info!("Starting Monad ESP32-S3 Protobuf Binary Telemetry");
    info!("Device ID     : {}", device_id);
    info!("Sampling Rate : {} Hz (2.0 ms INT-driven on GPIO41)", SAMPLE_RATE_HZ);
    info!("Data Format   : Google Protobuf (telemetry.SensorReading)");
    info!("Storage Mode  : Single session file per recording (session_xxxx.mcap)");
    info!("Wakeup Mode   : BLE Remote Wakeup ('{}')", ble_device_name);
    info!("Local Domain  : http://{} (mDNS)", mdns_domain);
    info!("UART Telemetry: OFF (High Performance Mode)");
    info!("==================================================");

    let peripherals = Peripherals::take()?;

    // 拆分射频调制解调器为 WiFi 与 Bluetooth 两个独立外设
    let (wifi_modem, bt_modem) = peripherals.modem.split();

    // 初始化 WiFi 底层驱动 (按需激活模式)
    let wifi = init_wifi(
        wifi_modem,
        sys_loop,
        nvs_partition,
    )?;

    // 录制状态控制器 (在 Web 端与后台落盘线程之间共享)
    let record_ctrl = Arc::new(Mutex::new(RecordControl::default()));

    // 创建活动跟踪器 (用于 Web 端与 WiFi 监控线程之间的轻量原子同步)
    let tracker = ActivityTracker::new();

    // 配置 GPIO42 (多功能按键传感器) 为带内部下拉输入 (Pull::Down)
    // 高电平有效：按下接 3.3V，未按下由内部下拉电阻稳定拉至 0V (GND)
    let record_btn_pin = esp_idf_svc::hal::gpio::PinDriver::input(
        peripherals.pins.gpio42,
        esp_idf_svc::hal::gpio::Pull::Down,
    )?;

    // 配置 GPIO2 (录制状态指示灯) 为推挽输出，默认拉低 (熄灭)
    let mut record_led_pin = esp_idf_svc::hal::gpio::PinDriver::output(
        peripherals.pins.gpio2,
    )?;
    let _ = record_led_pin.set_low();

    // ==========================================
    // 1. 初始化硬件外设 (I2C 总线与引脚)
    // SCL: GPIO1, SDA: GPIO14, ALRT: GPIO48
    // ==========================================
    info!("Initializing shared I2C bus on SCL=GPIO1, SDA=GPIO14 @ 200kHz...");
    let i2c_config = I2cConfig::new()
        .baudrate(200.kHz().into())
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
        peripherals.sdmmc0,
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
    let sampling_enabled = Arc::new(AtomicBool::new(false));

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

    // 启动后台系统监控任务 (管理 WiFi 节能、GPIO42 多功能按键与 GPIO2 状态指示灯)
    let monitor_running = running.clone();
    let monitor_record_ctrl = record_ctrl.clone();
    let monitor_ble_name = ble_device_name.clone();
    let monitor_mdns_hostname = mdns_hostname.clone();
    let monitor_mdns_domain = mdns_domain.clone();
    let monitor_cfg = ThreadSpawnConfiguration {
        name: Some(CStr::from_bytes_with_nul(b"sys_mon\0").unwrap()),
        stack_size: 16384, // 16KB 栈，适度释放内存给 BLE 连接缓冲池
        priority: 5,
        ..Default::default()
    };
    monitor_cfg.set()?;
    let wifi_monitor_handle = std::thread::spawn(move || {
        let mut tick_counter: u32 = 0;

        let mut button_controller = button::ButtonController::new(
            record_btn_pin,
            record_led_pin,
            monitor_record_ctrl.clone(),
        );

        let (mut wifi_mgr, _wifi_status) = WifiManager::new(
            wifi,
            auth_shared.clone(),
            monitor_record_ctrl,
            tracker,
            WIFI_TIMEOUT_SECS,
            monitor_mdns_hostname,
            monitor_mdns_domain,
        );

        // 启动 BLE 蓝牙配网与唤醒服务
        let mut ble_server = match BleConfigServer::new(bt_modem, auth_shared.clone(), monitor_ble_name.clone()) {
            Ok(mut s) => {
                if let Err(e) = s.start() {
                    warn!("Failed to start BLE service: {:#}", e);
                }
                Some(s)
            }
            Err(e) => {
                warn!("Failed to initialize BLE config server: {:#}", e);
                None
            }
        };

        info!("==================================================");
        info!("📡 [Standby] BLE Wakeup Service Active ('{}')", monitor_ble_name);
        info!("Waiting for Bluetooth host to connect (Service: 0xFFF0)...");
        info!("- 0xFFF1 (Read/Write): Current SSID");
        info!("- 0xFFF2 (Write): Password");
        info!("- 0xFFF3 (Write 0x01): Wakeup and launch STA HTTP Server");
        info!("==================================================");

        while monitor_running.load(Ordering::Relaxed) {
            // 1. 每 25ms 轮询检测多功能按键与指示灯
            button_controller.tick(&mut wifi_mgr);

            // 2. 轮询 BLE 服务与唤醒指令 (方式 A)
            if let Some(ref mut ble) = ble_server {
                ble.poll();

                // 检测是否收到上位机发来的唤醒指令 (向 0xFFF3 写入 0x01)
                if let Some((maybe_ssid, maybe_pass)) = ble.take_wakeup() {
                    // 若上位机提交了新凭据，覆盖并持久化写入 NVS；否则保留原有的
                    if maybe_ssid.is_some() || maybe_pass.is_some() {
                        let (curr_ssid, curr_pass) = auth_shared.lock().unwrap().get_sta_credentials();
                        let final_ssid = maybe_ssid.unwrap_or(curr_ssid);
                        let final_pass = maybe_pass.unwrap_or(curr_pass);
                        info!("💾 [BLE Config] Saving updated WiFi credentials into NVS: SSID='{}'", final_ssid);
                        let _ = auth_shared.lock().unwrap().set_sta_credentials(&final_ssid, &final_pass);
                    } else {
                        info!("💾 [BLE Config] No credential change submitted, using existing WiFi settings.");
                    }

                    // 停止 BLE 广播，释放 2.4GHz 射频资源给高速 WiFi
                    ble.stop();

                    // 唤醒并启动 STA 模式 HTTP Server
                    info!("🚀 [BLE Wakeup] Starting STA mode WiFi & HTTP Server...");
                    if let Err(e) = wifi_mgr.start() {
                        warn!("WiFi STA start error: {:#}. Will retry in background.", e);
                    }
                }

                // 如果 WiFi 已关闭且 BLE 未运行，重新激活 BLE 待机广播
                if !wifi_mgr.is_active() && !ble.is_running() {
                    let _ = ble.start();
                }
            }

            // 3. 每 500ms (20 个 tick) 检查一次 WiFi 活动超时与自动重连
            tick_counter = tick_counter.wrapping_add(1);
            if tick_counter % 20 == 0 {
                if let Err(e) = wifi_mgr.check_and_handle() {
                    warn!("Error handling WiFi manager timeout: {:#}", e);
                }
            }

            std::thread::sleep(Duration::from_millis(button::TICK_MS));
        }

        // 线程退出时确保指示灯熄灭，WiFi 与 BLE 射频安全切断
        button_controller.shutdown();
        let _ = wifi_mgr.stop();
        if let Some(ref mut ble) = ble_server {
            ble.stop();
        }
    });

    // 启动 Core 1: 消费与落盘线程 (分配 16KB 栈，优先级提升至 10 以高优先级消耗数据队列)
    let consumer_cfg = ThreadSpawnConfiguration {
        name: Some(CStr::from_bytes_with_nul(b"logger\0").unwrap()),
        stack_size: 16384,
        priority: 10,
        pin_to_core: Some(Core::Core1),
        ..Default::default()
    };
    consumer_cfg.set()?;
    let logger_record_ctrl = record_ctrl.clone();
    let logger_sampling_enabled = sampling_enabled.clone();
    let logger_handle = std::thread::spawn(move || {
        logger_task(rx, logger_record_ctrl, has_sd_card, logger_sampling_enabled);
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
    let sampler_sampling_enabled = sampling_enabled.clone();
    let sampler_gpio41 = peripherals.pins.gpio41;
    let sampler_handle = std::thread::spawn(move || {
        sampler_task(
            i2c_driver,
            sampler_gpio41,
            tx,
            sampler_running,
            sampler_sampling_enabled,
        );
    });

    info!("==================================================");
    info!("Dual-core telemetry ready (sampling activates during recording @ {}Hz)", SAMPLE_RATE_HZ);
    info!("Recording into a single session_xxxx.mcap file on SD card.");
    info!("Press Enter or send 'q' in serial console to stop & write MCAP footer.");
    info!("==================================================");

    // 主线程等待各工作线程完成
    let _ = sampler_handle.join();
    let _ = logger_handle.join();
    let _ = wifi_monitor_handle.join();

    info!("All dual-core tasks completed cleanly. Exiting application.");
    Ok(())
}
