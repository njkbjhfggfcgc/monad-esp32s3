#![allow(dead_code)]

use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use esp_idf_svc::ble::gap::{BleAdvFields, BleAdvParams, GapEvent};
use esp_idf_svc::ble::gatt::server::{BleGattRegister, GattServices, GattsEvent};
use esp_idf_svc::ble::{ensure_addr, BleDriver, BleError, BleSecurity, BleUuid, HostEvent};
use esp_idf_svc::gatt_services;
use esp_idf_svc::hal::modem::BluetoothModem;
use log::{info, warn};

use crate::web::AuthStore;

pub const BLE_DEVICE_NAME_BASE: &str = "Monad-Ble";

// 自定义 16-bit BLE 基础服务 UUID
pub const SERVICE_UUID: BleUuid = BleUuid::uuid16(0xFFF0);
// 特征值 1: 当前配置的 WiFi SSID (可读可写)
pub const SSID_CHAR_UUID: BleUuid = BleUuid::uuid16(0xFFF1);
// 特征值 2: WiFi 密码 (只写)
pub const PASS_CHAR_UUID: BleUuid = BleUuid::uuid16(0xFFF2);
// 特征值 3: 唤醒控制与状态 (可读可写可通知，写入 0x01 触发唤醒)
pub const CTRL_CHAR_UUID: BleUuid = BleUuid::uuid16(0xFFF3);

// 编译期静态生成的 GATT 服务表 (零堆内存分配)
gatt_services!(SERVICES {
    primary(SERVICE_UUID) {
        chr(SSID_CHAR_UUID, Read | Write);
        chr(PASS_CHAR_UUID, Write);
        chr(CTRL_CHAR_UUID, Read | Write | Notify);
    }
});

static SSID_VAL_HANDLE: AtomicU16 = AtomicU16::new(0);
static PASS_VAL_HANDLE: AtomicU16 = AtomicU16::new(0);
static CTRL_VAL_HANDLE: AtomicU16 = AtomicU16::new(0);
static NEEDS_ADV: AtomicBool = AtomicBool::new(false);
static IS_ADVERTISING: AtomicBool = AtomicBool::new(false);

/// 共享的配网与唤醒状态
#[derive(Debug, Default)]
pub struct BleSharedState {
    pub pending_ssid: Option<String>,
    pub pending_pass: Option<String>,
    pub wakeup_requested: bool,
    pub is_connected: bool,
}

/// BLE 配网与唤醒服务端管理器
pub struct BleConfigServer<'d> {
    driver: BleDriver<'d, &'static GattServices<2>>,
    shared_state: Arc<Mutex<BleSharedState>>,
    auth_store: Arc<Mutex<AuthStore>>,
    device_name: String,
    driver_started: bool,
    is_running: bool,
    last_adv_attempt: Instant,
}

impl<'d> BleConfigServer<'d> {
    pub fn new(
        bt_modem: BluetoothModem<'d>,
        auth_store: Arc<Mutex<AuthStore>>,
        device_name: String,
    ) -> Result<Self> {
        info!("Initializing NimBLE BLE GATT configuration server (name='{}')...", device_name);

        let mut driver = BleDriver::new_with_services(bt_modem, &SERVICES)
            .context("Failed to create BleDriver")?;

        // 配置 BLE 安全参数 (设置为无输入无输出、不强制配对，平滑兼容 Android/iOS Just Works 握手)
        let sec = BleSecurity::new();
        if let Err(e) = driver.set_security(&sec) {
            warn!("Failed to configure BLE security: {:#}", e);
        }

        let shared_state = Arc::new(Mutex::new(BleSharedState::default()));

        // 1. 注册 GATT 服务事件回调 (Read, Write, Register)
        let gatt_shared = shared_state.clone();
        let gatt_auth = auth_store.clone();
        driver.gatts_subscribe(move |event| {
            match event {
                // 服务注册事件：保存特征值句柄
                GattsEvent::Register(BleGattRegister::Characteristic {
                    uuid, val_handle, ..
                }) => {
                    if uuid == SSID_CHAR_UUID {
                        SSID_VAL_HANDLE.store(val_handle, Ordering::Relaxed);
                    } else if uuid == PASS_CHAR_UUID {
                        PASS_VAL_HANDLE.store(val_handle, Ordering::Relaxed);
                    } else if uuid == CTRL_CHAR_UUID {
                        CTRL_VAL_HANDLE.store(val_handle, Ordering::Relaxed);
                    }
                }

                // 上位机读取特征值
                GattsEvent::Read {
                    attr_handle, mut reply, ..
                } => {
                    if attr_handle == SSID_VAL_HANDLE.load(Ordering::Relaxed) {
                        // 报告当前配置的 WiFi 名称
                        let current_ssid = {
                            let s = gatt_shared.lock().unwrap();
                            if let Some(ref p) = s.pending_ssid {
                                p.clone()
                            } else {
                                gatt_auth.lock().unwrap().get_sta_credentials().0
                            }
                        };
                        info!("🔘 [BLE] Host read current SSID: '{}'", current_ssid);
                        let _ = reply.append(current_ssid.as_bytes());
                    } else if attr_handle == CTRL_VAL_HANDLE.load(Ordering::Relaxed) {
                        let is_waking = gatt_shared.lock().unwrap().wakeup_requested;
                        let status_str = if is_waking { "WAKING_UP" } else { "STANDBY" };
                        let _ = reply.append(status_str.as_bytes());
                    }
                }

                // 上位机写入特征值
                GattsEvent::Write {
                    attr_handle, data, ..
                } => {
                    let mut buf = [0u8; 64];
                    let read_len = data.read(&mut buf).unwrap_or(0);
                    let payload = &buf[..read_len];

                    if attr_handle == SSID_VAL_HANDLE.load(Ordering::Relaxed) {
                        if let Ok(ssid) = std::str::from_utf8(payload) {
                            let trimmed = ssid.trim().to_string();
                            info!("🔘 [BLE] Host updated SSID: '{}'", trimmed);
                            let mut s = gatt_shared.lock().unwrap();
                            s.pending_ssid = Some(trimmed);
                        }
                    } else if attr_handle == PASS_VAL_HANDLE.load(Ordering::Relaxed) {
                        if let Ok(pass) = std::str::from_utf8(payload) {
                            let trimmed = pass.trim().to_string();
                            info!("🔘 [BLE] Host updated Password (length={})", trimmed.len());
                            let mut s = gatt_shared.lock().unwrap();
                            s.pending_pass = Some(trimmed);
                        }
                    } else if attr_handle == CTRL_VAL_HANDLE.load(Ordering::Relaxed) {
                        // 方式 A：接收来自上位机的唤醒指令 (0x01 或 "1" 或 "START")
                        let is_wake_cmd = payload.first() == Some(&0x01)
                            || payload.first() == Some(&b'1')
                            || payload == b"START";

                        if is_wake_cmd {
                            info!("🔘 [BLE] Wakeup command (0x01) received from host! Triggering STA HTTP Server...");
                            let mut s = gatt_shared.lock().unwrap();
                            s.wakeup_requested = true;
                        }
                    }
                }

                _ => {}
            }

            0 // ATT success status
        });

        // 2. 注册主机同步回调 (NimBLE 就绪后启动广播)
        driver.host_subscribe(|event| {
            if let HostEvent::Sync = event {
                info!("NimBLE host synced, ready for advertising");
                NEEDS_ADV.store(true, Ordering::Relaxed);
            }
        });

        // 3. 注册 GAP 连接/断开回调
        let gap_shared = shared_state.clone();
        driver.gap_subscribe(move |event| {
            match event {
                GapEvent::Connect { conn_handle, status } => {
                    info!("🔘 [BLE] Peer connected (handle: {}, status: {:?})", conn_handle, status);
                    gap_shared.lock().unwrap().is_connected = true;
                    IS_ADVERTISING.store(false, Ordering::Relaxed);
                }
                GapEvent::Disconnect { conn_handle, reason } => {
                    info!("🔘 [BLE] Peer disconnected (handle: {}, reason: {})", conn_handle, reason);
                    let mut s = gap_shared.lock().unwrap();
                    s.is_connected = false;
                    // 如果尚未触发唤醒，断开后重新广播
                    if !s.wakeup_requested {
                        NEEDS_ADV.store(true, Ordering::Relaxed);
                    }
                }
                GapEvent::Mtu { conn_handle, value } => {
                    info!("🔘 [BLE] MTU negotiated to {} (handle: {})", value, conn_handle);
                }
                _ => {}
            }
            0
        });

        Ok(Self {
            driver,
            shared_state,
            auth_store,
            device_name,
            driver_started: false,
            is_running: false,
            last_adv_attempt: Instant::now(),
        })
    }

    /// 启动 BLE 服务并在底层硬件同步后自动开始向外广播
    pub fn start(&mut self) -> Result<()> {
        if self.is_running {
            return Ok(());
        }

        info!("Starting BLE configuration service...");
        if !self.driver_started {
            self.driver.start().context("Failed to start BLE host")?;
            self.driver_started = true;
            // 关键：绝对不能在此处立即调用 start_advertising！
            // 必须等待 NimBLE 控制器硬件在后台完成同步并触发 HostEvent::Sync 回调
            // 同步完成后会将 NEEDS_ADV 置为 true，随后在 poll() 中安全启动广播，防止空指针崩溃。
        } else {
            // 驱动先前已初始化过并已处于同步状态，直接标记需要重新开始广播
            NEEDS_ADV.store(true, Ordering::Relaxed);
        }

        self.is_running = true;
        Ok(())
    }

    /// 停止 BLE 广播与射频服务 (唤醒 WiFi 时调用以独占 2.4GHz 射频资源)
    pub fn stop(&mut self) {
        if !self.is_running {
            return;
        }

        info!("Stopping BLE advertising to hand over RF to WiFi STA...");
        let _ = self.driver.adv_stop();
        IS_ADVERTISING.store(false, Ordering::Relaxed);
        self.is_running = false;
    }

    /// 定期维护广播状态 (在监控循环中调用)
    pub fn poll(&mut self) {
        if !self.is_running {
            return;
        }

        if NEEDS_ADV.load(Ordering::Relaxed) {
            if self.last_adv_attempt.elapsed() < Duration::from_secs(2) {
                return;
            }
            self.last_adv_attempt = Instant::now();
            NEEDS_ADV.store(false, Ordering::Relaxed);
            if let Err(e) = self.start_advertising() {
                warn!("Failed to start BLE advertising: {:#}", e);
                NEEDS_ADV.store(true, Ordering::Relaxed);
            }
        }
    }

    /// 检查并提取唤醒指令。若有新凭据则一并返回并清理标志位
    pub fn take_wakeup(&self) -> Option<(Option<String>, Option<String>)> {
        let mut s = self.shared_state.lock().unwrap();
        if s.wakeup_requested {
            s.wakeup_requested = false;
            let ssid = s.pending_ssid.take();
            let pass = s.pending_pass.take();
            Some((ssid, pass))
        } else {
            None
        }
    }

    /// 是否处于运行状态
    pub fn is_running(&self) -> bool {
        self.is_running
    }

    /// 配置并启动 Legacy BLE 广播
    fn start_advertising(&self) -> Result<(), BleError> {
        ensure_addr(false)?;
        self.driver.set_device_name(&self.device_name)?;

        let fields = BleAdvFields {
            flags: 0x06, // LE General Discoverable, BR/EDR unsupported
            name: Some(&self.device_name),
            ..Default::default()
        };
        self.driver.adv_set_fields(&fields)?;

        let params = BleAdvParams {
            conn_mode: 2,   // Connectable
            disc_mode: 2,   // General discoverable
            itvl_min: 0x30, // 30 ms (0.625ms * 48)
            itvl_max: 0x60, // 60 ms
            ..Default::default()
        };

        // 动态推断正确的地址类型 (Public vs Random)，避免手机握手时由于地址类型不匹配被拒
        let mut own_addr_type = 0u8;
        unsafe {
            let rc = esp_idf_svc::sys::ble_hs_id_infer_auto(0, &mut own_addr_type);
            if rc != 0 {
                warn!("ble_hs_id_infer_auto error code: {}", rc);
            }
        }

        self.driver.adv_start(own_addr_type, &params)?;
        IS_ADVERTISING.store(true, Ordering::Relaxed);
        info!(
            "📡 [BLE] Advertising active as '{}' (AddrType: {}, Service: 0xFFF0)",
            self.device_name, own_addr_type
        );
        Ok(())
    }
}
