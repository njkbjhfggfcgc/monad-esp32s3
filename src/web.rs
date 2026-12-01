#![allow(dead_code)]

use std::fs::File;
use std::io::Read as IoRead;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use anyhow::{anyhow, Context, Result};
use embedded_svc::http::server::Request;
use embedded_svc::http::Method;
use embedded_svc::io::Write as EmbedWrite;
use embedded_svc::wifi::{AuthMethod, ClientConfiguration, Configuration};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::modem::WifiModem;
use esp_idf_svc::http::server::{Configuration as HttpServerConfig, EspHttpServer};
use esp_idf_svc::nvs::{EspDefaultNvs, EspDefaultNvsPartition};
use esp_idf_svc::wifi::{BlockingWifi, EspWifi};
use log::{info, warn};

use crate::mdns::MdnsManager;

pub const DEFAULT_USERNAME: &str = "user";

/// STA 默认热点连接凭据（首次开机写入 NVS 持久化）
pub const DEFAULT_STA_SSID: &str = "201";
pub const DEFAULT_STA_PASS: &str = "12345678";

/// 户外移动采集低功耗配置 (无操作超时)
pub const WIFI_TIMEOUT_SECS: u64 = 60;

/// HTTP 心跳检测配置
pub const HEARTBEAT_INTERVAL: Duration = Duration::from_secs(1);
pub const HEARTBEAT_MAX_MISSES: u32 = 15;

static START_TIME: OnceLock<Instant> = OnceLock::new();

/// 获取单调递增的秒级时间戳 (安全无时钟回拨)
#[inline]
pub fn monotonic_secs() -> u32 {
    let start = START_TIME.get_or_init(Instant::now);
    start.elapsed().as_secs() as u32
}

/// 录制控制与状态同步
#[derive(Debug, Clone)]
pub struct RecordControl {
    /// 目标状态请求：None 无动作，Some(true) 请求开启，Some(false) 请求停止
    pub request: Option<bool>,
    /// 当前是否正在录制
    pub is_recording: bool,
    /// 当前会话文件 (如 "session_0001.mcap")
    pub current_session: String,
    /// 本次会话已录制帧数
    pub frames_recorded: u64,
}

impl Default for RecordControl {
    fn default() -> Self {
        Self {
            request: None,
            is_recording: false,
            current_session: String::new(),
            frames_recorded: 0,
        }
    }
}

/// NVS 凭据持久化存储
pub struct AuthStore {
    nvs: EspDefaultNvs,
    cached_password: Option<String>,
    cached_sta_ssid: String,
    cached_sta_pass: String,
    cached_dev_id: String,
}

fn is_valid_device_id(id: &str) -> bool {
    id.len() == 4 && id.bytes().all(|b| b.is_ascii_hexdigit())
}

fn generate_device_id() -> String {
    let mut buf = [0u8; 2];
    unsafe {
        esp_idf_svc::sys::esp_fill_random(buf.as_mut_ptr() as *mut core::ffi::c_void, buf.len());
    }
    format!("{:02x}{:02x}", buf[0], buf[1])
}

impl AuthStore {
    pub fn new(partition: EspDefaultNvsPartition) -> Result<(Self, bool)> {
        let nvs = EspDefaultNvs::new(partition, "auth", true)
            .context("Failed to open NVS 'auth' namespace")?;

        let mut buf = [0u8; 64];
        let cached_password = match nvs.get_str("password", &mut buf) {
            Ok(Some(s)) => {
                let trimmed = s.trim().to_string();
                if !trimmed.is_empty() {
                    Some(trimmed)
                } else {
                    None
                }
            }
            _ => None,
        };

        // 读取或持久化 STA WiFi 名称
        let mut ssid_buf = [0u8; 64];
        let cached_sta_ssid = match nvs.get_str("sta_ssid", &mut ssid_buf) {
            Ok(Some(s)) if !s.trim().is_empty() => s.trim().to_string(),
            _ => {
                let default_ssid = DEFAULT_STA_SSID;
                if let Err(e) = nvs.set_str("sta_ssid", default_ssid) {
                    warn!("Failed to persist default STA SSID into NVS: {:#}", e);
                } else {
                    info!("Persisted default STA SSID into NVS: '{}'", default_ssid);
                }
                default_ssid.to_string()
            }
        };

        // 读取或持久化 STA WiFi 密码
        let mut pass_buf = [0u8; 64];
        let cached_sta_pass = match nvs.get_str("sta_pass", &mut pass_buf) {
            Ok(Some(s)) => s.trim().to_string(),
            _ => {
                let default_pass = DEFAULT_STA_PASS;
                if let Err(e) = nvs.set_str("sta_pass", default_pass) {
                    warn!("Failed to persist default STA Password into NVS: {:#}", e);
                } else {
                    info!("Persisted default STA Password into NVS");
                }
                default_pass.to_string()
            }
        };

        // 读取或生成设备唯一标识 (4 位小写十六进制)
        let mut dev_id_buf = [0u8; 16];
        let (cached_dev_id, dev_id_generated) = match nvs.get_str("dev_id", &mut dev_id_buf) {
            Ok(Some(s)) if is_valid_device_id(s.trim()) => (s.trim().to_string(), false),
            _ => {
                let dev_id = generate_device_id();
                nvs.set_str("dev_id", &dev_id)
                    .context("Failed to persist dev_id into NVS")?;
                info!("Generated and persisted device ID: '{}'", dev_id);
                (dev_id, true)
            }
        };

        Ok((
            Self {
                nvs,
                cached_password,
                cached_sta_ssid,
                cached_sta_pass,
                cached_dev_id,
            },
            dev_id_generated,
        ))
    }

    /// 获取 STA 模式的 SSID 与密码
    pub fn get_sta_credentials(&self) -> (String, String) {
        (self.cached_sta_ssid.clone(), self.cached_sta_pass.clone())
    }

    /// 更新 STA 模式的 SSID 与密码并持久化写入 NVS
    pub fn set_sta_credentials(&mut self, ssid: &str, password: &str) -> Result<()> {
        let trimmed_ssid = ssid.trim();
        let trimmed_pass = password.trim();
        if trimmed_ssid.is_empty() {
            return Err(anyhow!("STA SSID cannot be empty"));
        }
        self.nvs
            .set_str("sta_ssid", trimmed_ssid)
            .context("Failed to store sta_ssid into NVS")?;
        self.nvs
            .set_str("sta_pass", trimmed_pass)
            .context("Failed to store sta_pass into NVS")?;
        self.cached_sta_ssid = trimmed_ssid.to_string();
        self.cached_sta_pass = trimmed_pass.to_string();
        info!("Updated STA credentials in NVS: SSID='{}'", trimmed_ssid);
        Ok(())
    }

    /// 检查是否已经设置用户密码
    pub fn is_registered(&self) -> bool {
        self.cached_password.is_some()
    }

    /// 获取已保存的用户密码
    pub fn get_password(&self) -> Option<String> {
        self.cached_password.clone()
    }

    /// 保存密码并持久化至 NVS
    pub fn set_password(&mut self, password: &str) -> Result<()> {
        let trimmed = password.trim();
        if trimmed.len() < 8 {
            return Err(anyhow!("Password must be at least 8 characters"));
        }
        self.nvs
            .set_str("password", trimmed)
            .context("Failed to store password into NVS")?;
        self.cached_password = Some(trimmed.to_string());
        info!("User 'user' password committed to NVS.");
        Ok(())
    }

    /// 清除密码，恢复为开放免密模式 (Open Mode)
    pub fn clear_password(&mut self) -> Result<()> {
        let _ = self.nvs.remove("password");
        self.cached_password = None;
        info!("User password cleared from NVS. System reset to open mode.");
        Ok(())
    }

    /// 获取设备唯一标识 (4 位小写十六进制)
    pub fn device_id(&self) -> &str {
        &self.cached_dev_id
    }

    /// 恢复出厂设置：清除应用配置键，保留 NVS 分区中的其他系统数据
    pub fn factory_reset_app_config(&mut self) -> Result<()> {
        for key in ["password", "sta_ssid", "sta_pass", "dev_id"] {
            let _ = self.nvs.remove(key);
        }

        let new_dev_id = generate_device_id();

        self.cached_password = None;
        self.cached_sta_ssid = DEFAULT_STA_SSID.to_string();
        self.cached_sta_pass = DEFAULT_STA_PASS.to_string();
        self.cached_dev_id = new_dev_id.clone();

        // Persist default STA credentials and a fresh device ID for next boot.
        self.nvs
            .set_str("sta_ssid", DEFAULT_STA_SSID)
            .context("Failed to persist default STA SSID during factory reset")?;
        self.nvs
            .set_str("sta_pass", DEFAULT_STA_PASS)
            .context("Failed to persist default STA password during factory reset")?;
        self.nvs
            .set_str("dev_id", &new_dev_id)
            .context("Failed to persist new dev_id during factory reset")?;

        info!(
            "Factory reset completed: app NVS keys cleared, defaults restored, new device ID '{}'.",
            new_dev_id
        );
        Ok(())
    }

    /// 检查请求是否具备访问权限（未设置密码则免密开放放行）
    pub fn is_authorized(&self, auth_header: Option<&str>) -> bool {
        if self.cached_password.is_none() {
            return true;
        }
        self.verify_auth(auth_header)
    }

    /// 校验 HTTP Basic Auth 认证请求头
    pub fn verify_auth(&self, auth_header: Option<&str>) -> bool {
        let Some(stored_pass) = &self.cached_password else {
            return true;
        };

        let Some(header) = auth_header else {
            return false;
        };

        let trimmed = header.trim();
        if !trimmed.starts_with("Basic ") {
            return false;
        }

        let b64 = trimmed[6..].trim();
        if let Some(decoded) = base64_decode(b64) {
            if let Ok(credentials) = String::from_utf8(decoded) {
                if let Some((user, pass)) = credentials.split_once(':') {
                    return user == DEFAULT_USERNAME && pass == stored_pass;
                }
            }
        }

        false
    }
}

/// 简易纯 Rust Base64 解码器 (零外部依赖)
fn base64_decode(input: &str) -> Option<Vec<u8>> {
    const TABLE: [i8; 256] = {
        let mut t = [-1i8; 256];
        let mut i = 0usize;
        while i < 26 {
            t[(b'A' + i as u8) as usize] = i as i8;
            t[(b'a' + i as u8) as usize] = (i + 26) as i8;
            i += 1;
        }
        let mut d = 0usize;
        while d < 10 {
            t[(b'0' + d as u8) as usize] = (d + 52) as i8;
            d += 1;
        }
        t[b'+' as usize] = 62;
        t[b'/' as usize] = 63;
        t
    };

    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len() * 3 / 4);
    let mut buf = 0u32;
    let mut bits = 0u32;

    for &b in bytes {
        if b == b'=' || b.is_ascii_whitespace() {
            continue;
        }
        let val = TABLE[b as usize];
        if val < 0 {
            return None;
        }
        buf = (buf << 6) | (val as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((buf >> bits) as u8);
            buf &= (1 << bits) - 1;
        }
    }

    Some(out)
}

/// Web 活动跟踪与自动休眠控制器
#[derive(Clone)]
pub struct ActivityTracker {
    last_activity_secs: Arc<AtomicU32>,
    shutdown_requested: Arc<AtomicBool>,
    reconfig_sta: Arc<Mutex<Option<(String, String)>>>,
}

impl ActivityTracker {
    pub fn new() -> Self {
        Self {
            last_activity_secs: Arc::new(AtomicU32::new(monotonic_secs())),
            shutdown_requested: Arc::new(AtomicBool::new(false)),
            reconfig_sta: Arc::new(Mutex::new(None)),
        }
    }

    /// 收到任何 HTTP 请求时刷新活跃时间
    #[inline]
    pub fn touch(&self) {
        self.last_activity_secs.store(monotonic_secs(), Ordering::Relaxed);
    }

    /// 请求立即关闭 WiFi 射频
    #[inline]
    pub fn request_shutdown(&self) {
        self.shutdown_requested.store(true, Ordering::Relaxed);
    }

    /// 检查并重置立即关闭请求
    #[inline]
    pub fn take_shutdown_request(&self) -> bool {
        self.shutdown_requested.swap(false, Ordering::Relaxed)
    }

    /// 请求更新 STA 热点名称与密码
    #[inline]
    pub fn request_sta_reconfig(&self, ssid: String, pass: String) {
        let mut guard = self.reconfig_sta.lock().unwrap();
        *guard = Some((ssid, pass));
    }

    /// 提取待更新的 STA 配置
    #[inline]
    pub fn take_sta_reconfig(&self) -> Option<(String, String)> {
        let mut guard = self.reconfig_sta.lock().unwrap();
        guard.take()
    }

    /// 获取自上次活动以来的秒数
    #[inline]
    pub fn elapsed_secs(&self) -> u64 {
        let elapsed = monotonic_secs().saturating_sub(self.last_activity_secs.load(Ordering::Relaxed));
        elapsed as u64
    }

    /// 获取自动关闭剩余秒数
    #[inline]
    pub fn remaining_secs(&self, timeout_secs: u64) -> u64 {
        timeout_secs.saturating_sub(self.elapsed_secs())
    }

    /// 是否已超时
    #[inline]
    pub fn is_timed_out(&self, timeout_secs: u64) -> bool {
        self.elapsed_secs() >= timeout_secs
    }
}

/// WiFi STA (Station) 客户端配置辅助函数
pub fn configure_sta(
    wifi: &mut BlockingWifi<EspWifi<'static>>,
    ssid: &str,
    password: &str,
) -> Result<()> {
    let auth_method = if password.is_empty() {
        AuthMethod::None
    } else if password.len() < 8 {
        warn!(
            "STA password '{}' is shorter than 8 characters (WPA2 standard requires >= 8 chars). Setting auth threshold to None to prevent driver error.",
            password
        );
        AuthMethod::None
    } else {
        AuthMethod::WPA2Personal
    };

    let client_config = ClientConfiguration {
        ssid: ssid.try_into().unwrap_or_default(),
        password: password.try_into().unwrap_or_default(),
        auth_method,
        ..Default::default()
    };

    wifi.set_configuration(&Configuration::Client(client_config))
        .context("Failed to configure WiFi STA")?;
    Ok(())
}

/// 初始化 WiFi 底层驱动 (此时射频未开启，由 WifiManager 按需启停)
pub fn init_wifi(
    modem: WifiModem<'static>,
    sys_loop: EspSystemEventLoop,
    nvs_partition: EspDefaultNvsPartition,
) -> Result<BlockingWifi<EspWifi<'static>>> {
    info!("Preparing WiFi driver for ESP32-S3...");

    let wifi = BlockingWifi::wrap(
        EspWifi::new(modem, sys_loop.clone(), Some(nvs_partition))?,
        sys_loop,
    )?;

    Ok(wifi)
}

/// WiFi 运行时状态快照（供 Web API 轮询展示）
#[derive(Debug, Clone)]
pub struct WifiStatusInfo {
    pub is_active: bool,
    pub sta_ssid: String,
    pub sta_ip: Option<String>,
    pub sta_connected: bool,
    pub mdns_domain: String,
}

/// STA 模式 WiFi 与 HTTP 服务器生命周期管理器
pub struct WifiManager {
    wifi: BlockingWifi<EspWifi<'static>>,
    server: Option<EspHttpServer<'static>>,
    auth_store: Arc<Mutex<AuthStore>>,
    record_ctrl: Arc<Mutex<RecordControl>>,
    tracker: ActivityTracker,
    is_active: bool,
    timeout_secs: u64,
    status_info: Arc<Mutex<WifiStatusInfo>>,
    last_sta_connect_attempt: Instant,
    mdns: MdnsManager,
    mdns_hostname: String,
    mdns_domain: String,
    heartbeat_seen: Arc<AtomicBool>,
    heartbeat_misses: u32,
    last_heartbeat_check: Instant,
}

impl WifiManager {
    pub fn new(
        wifi: BlockingWifi<EspWifi<'static>>,
        auth_store: Arc<Mutex<AuthStore>>,
        record_ctrl: Arc<Mutex<RecordControl>>,
        tracker: ActivityTracker,
        timeout_secs: u64,
        mdns_hostname: String,
        mdns_domain: String,
    ) -> (Self, Arc<Mutex<WifiStatusInfo>>) {
        let (initial_ssid, _) = auth_store.lock().unwrap().get_sta_credentials();
        let status_info = Arc::new(Mutex::new(WifiStatusInfo {
            is_active: false,
            sta_ssid: initial_ssid,
            sta_ip: None,
            sta_connected: false,
            mdns_domain: mdns_domain.clone(),
        }));

        let mgr = Self {
            wifi,
            server: None,
            auth_store,
            record_ctrl,
            tracker,
            is_active: false,
            timeout_secs,
            status_info: status_info.clone(),
            last_sta_connect_attempt: Instant::now(),
            mdns: MdnsManager::new(),
            mdns_hostname,
            mdns_domain,
            heartbeat_seen: Arc::new(AtomicBool::new(false)),
            heartbeat_misses: 0,
            last_heartbeat_check: Instant::now(),
        };

        (mgr, status_info)
    }

    /// 当前 WiFi 与 Web 服务是否开启
    pub fn is_active(&self) -> bool {
        self.is_active
    }

    /// 开启 WiFi 射频并启动 HTTP API 服务器
    pub fn start(&mut self) -> Result<()> {
        if self.is_active {
            self.tracker.touch();
            return Ok(());
        }

        let (ssid, pass) = {
            let auth = self.auth_store.lock().unwrap();
            auth.get_sta_credentials()
        };

        info!("Starting WiFi in STA mode (SSID: '{}')...", ssid);
        configure_sta(&mut self.wifi, &ssid, &pass)?;

        self.wifi
            .start()
            .context("Failed to start WiFi hardware for STA")?;
        info!("WiFi hardware started in STA mode, connecting to '{}'...", ssid);

        let _ = self.wifi.connect();
        self.last_sta_connect_attempt = Instant::now();

        self.heartbeat_seen.store(false, Ordering::Relaxed);
        self.heartbeat_misses = 0;
        self.last_heartbeat_check = Instant::now();

        let server = start_web_server(
            self.auth_store.clone(),
            self.record_ctrl.clone(),
            self.tracker.clone(),
            self.status_info.clone(),
            self.heartbeat_seen.clone(),
        )
        .context("Failed to start HTTP server")?;

        self.server = Some(server);
        self.is_active = true;
        self.tracker.touch();

        // 启动 mDNS 局域网服务广播
        if let Err(e) = self
            .mdns
            .start(&self.mdns_hostname, "Monad ESP32-S3 Telemetry", 80)
        {
            warn!("Could not start mDNS responder: {:#}", e);
        }

        let sta_connected = self.wifi.is_connected().unwrap_or(false);
        let sta_ip = self
            .wifi
            .wifi()
            .sta_netif()
            .get_ip_info()
            .ok()
            .map(|info| info.ip.to_string())
            .filter(|ip| ip != "0.0.0.0");

        {
            let mut s = self.status_info.lock().unwrap();
            s.is_active = true;
            s.sta_ssid = ssid.clone();
            s.sta_ip = sta_ip.clone();
            s.sta_connected = sta_connected;
            s.mdns_domain = self.mdns_domain.clone();
        }

        info!("==================================================");
        info!("🌐 [STA Server] HTTP server is active (DHCP may still be pending)");
        info!("SSID       : '{}'", ssid);
        if let Some(ip) = sta_ip {
            info!("IP Address : http://{}", ip);
        } else {
            info!("IP Address : pending (will be updated after DHCP lease acquisition)");
        }
        info!("mDNS Host  : http://{}", self.mdns_domain);
        info!("==================================================");

        Ok(())
    }

    /// 完全关闭 WiFi 射频并销毁 HTTP 服务任务
    pub fn stop(&mut self) -> Result<()> {
        if !self.is_active {
            return Ok(());
        }

        info!("Shutting down Web Server & WiFi RF...");
        self.server = None;
        self.mdns.stop();

        if let Err(e) = self.wifi.stop() {
            warn!("Warning while stopping WiFi: {:#}", e);
        }

        self.is_active = false;
        {
            let mut s = self.status_info.lock().unwrap();
            s.is_active = false;
            s.sta_connected = false;
            s.sta_ip = None;
        }

        info!("💤 WiFi & Web Server Deactivated.");
        Ok(())
    }

    /// 切换 WiFi 开启/关闭状态 (供物理按键调用)
    pub fn toggle(&mut self) -> Result<()> {
        if self.is_active {
            self.stop()
        } else {
            self.start()
        }
    }

    /// 恢复出厂设置：清除应用配置键 (不重启，调用方决定后续动作)
    pub fn factory_reset_app_config(&self) -> Result<()> {
        info!("Factory reset requested: clearing app NVS config keys...");
        let mut auth = self
            .auth_store
            .lock()
            .map_err(|_| anyhow!("Failed to lock AuthStore for factory reset"))?;
        auth.factory_reset_app_config()
            .context("Failed to clear app NVS config keys during factory reset")?;
        info!("Factory reset: app NVS config keys cleared.");
        Ok(())
    }

    /// 定期检查超时与关闭/重连请求 (供后台监控线程调用)
    pub fn check_and_handle(&mut self) -> Result<()> {
        // 1. 检查是否有来自 Web 端更新 STA WiFi 配置的请求
        if let Some((ssid, pass)) = self.tracker.take_sta_reconfig() {
            info!("Applying new STA credentials: SSID='{}'", ssid);
            if let Ok(mut auth) = self.auth_store.lock() {
                let _ = auth.set_sta_credentials(&ssid, &pass);
            }
            if self.is_active {
                info!("Restarting STA connection with new credentials...");
                let _ = self.stop();
                let _ = self.start();
                return Ok(());
            }
        }

        // 2. 检查是否有来自 Web 端请求关闭 WiFi 射频
        if self.tracker.take_shutdown_request() {
            info!("⚡ Immediate WiFi shutdown requested via Web API.");
            self.stop()?;
            return Ok(());
        }

        // 3. HTTP 心跳检测：1s 检查一次，连续 15 次未收到则关闭 WiFi 并交由 BLE 恢复上线
        if !self.is_active {
            return Ok(());
        }

        if self.last_heartbeat_check.elapsed() >= HEARTBEAT_INTERVAL {
            self.last_heartbeat_check = Instant::now();
            if self.heartbeat_seen.swap(false, Ordering::Relaxed) {
                self.heartbeat_misses = 0;
            } else {
                self.heartbeat_misses = self.heartbeat_misses.saturating_add(1);
                warn!(
                    "Heartbeat missed ({}/{})",
                    self.heartbeat_misses, HEARTBEAT_MAX_MISSES
                );
                if self.heartbeat_misses >= HEARTBEAT_MAX_MISSES {
                    warn!(
                        "Heartbeat timeout: {} consecutive misses. Stopping WiFi/HTTP server and restoring BLE standby.",
                        self.heartbeat_misses
                    );
                    self.stop()?;
                    return Ok(());
                }
            }
        }

        let is_connected = self.wifi.is_connected().unwrap_or(false);
        if !is_connected {
            // 每隔 10 秒尝试重连一次，避免在 sys_mon 中阻塞等待 DHCP
            if self.last_sta_connect_attempt.elapsed() >= Duration::from_secs(10) {
                self.last_sta_connect_attempt = Instant::now();
                let (ssid, _) = self.auth_store.lock().unwrap().get_sta_credentials();
                info!("[STA Server] WiFi disconnected. Attempting to reconnect to '{}'...", ssid);
                let _ = self.wifi.connect();
            }
            let mut s = self.status_info.lock().unwrap();
            s.sta_connected = false;
            s.sta_ip = None;
        } else {
            let mut s = self.status_info.lock().unwrap();
            s.sta_connected = true;
            if s.sta_ip.is_none() || s.sta_ip.as_deref() == Some("0.0.0.0") {
                if let Ok(info) = self.wifi.wifi().sta_netif().get_ip_info() {
                    if !info.ip.is_unspecified() {
                        let ip = info.ip.to_string();
                        info!("🌐 [STA Server] IP acquired: http://{}", ip);
                        s.sta_ip = Some(ip);
                    }
                }
            }
        }

        Ok(())
    }
}

/// 启动嵌入式 HTTP API 服务器 (纯 RESTful API 模式)
pub fn start_web_server(
    auth_store: Arc<Mutex<AuthStore>>,
    record_ctrl: Arc<Mutex<RecordControl>>,
    tracker: ActivityTracker,
    wifi_status: Arc<Mutex<WifiStatusInfo>>,
    heartbeat_seen: Arc<AtomicBool>,
) -> Result<EspHttpServer<'static>> {
    let server_config = HttpServerConfig {
        stack_size: 10240,
        max_uri_handlers: 12,
        ..Default::default()
    };

    let mut server = EspHttpServer::new(&server_config)
        .context("Failed to start EspHttpServer")?;

    // ==========================================
    // 路由 1: GET / (根路径: 基本信息与 API 引导 JSON)
    // ==========================================
    let tracker_for_root = tracker.clone();
    let wifi_status_for_root = wifi_status.clone();
    server.fn_handler("/", Method::Get, move |req| {
        tracker_for_root.touch();
        let ws = wifi_status_for_root.lock().unwrap();
        let ip = ws.sta_ip.as_deref().unwrap_or("none");
        let json = format!(
            r#"{{"service":"monad-esp32s3","status":"online","ip":"{}","mdns":"http://{}"}}"#,
            ip, ws.mdns_domain
        );
        send_json_response(req, 200, &json)
    })?;

    // ==========================================
    // 路由 2: GET /api/status (查询运行与录制状态)
    // ==========================================
    let auth_for_status = auth_store.clone();
    let ctrl_for_status = record_ctrl.clone();
    let tracker_for_status = tracker.clone();
    let wifi_status_for_status = wifi_status.clone();
    server.fn_handler::<anyhow::Error, _>("/api/status", Method::Get, move |req| {
        tracker_for_status.touch();
        let auth = auth_for_status.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let ctrl = ctrl_for_status.lock().unwrap();
        let wifi_info = wifi_status_for_status.lock().unwrap();

        let json = format!(
            r#"{{"recording":{},"session":"{}","frames":{},"sta_ssid":"{}","sta_ip":"{}","sta_connected":{},"mdns":"{}"}}"#,
            ctrl.is_recording,
            ctrl.current_session,
            ctrl.frames_recorded,
            wifi_info.sta_ssid,
            wifi_info.sta_ip.as_deref().unwrap_or(""),
            wifi_info.sta_connected,
            wifi_info.mdns_domain
        );

        send_json_response(req, 200, &json)
    })?;

    // ==========================================
    // 路由 3: GET /api/files (录制文件列表查询)
    // ==========================================
    let auth_for_files = auth_store.clone();
    let tracker_for_files = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/files", Method::Get, move |req| {
        tracker_for_files.touch();
        let auth = auth_for_files.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let dir_entries = match std::fs::read_dir("/sdcard") {
            Ok(entries) => entries,
            Err(e) => {
                warn!("Failed to read /sdcard: {:#}", e);
                return send_json_response(
                    req,
                    500,
                    r#"{"status":"error","message":"failed to read sdcard"}"#,
                );
            }
        };

        let mut files: Vec<(String, u64)> = Vec::new();
        for entry in dir_entries.flatten() {
            let Ok(name) = entry.file_name().into_string() else {
                continue;
            };
            if !is_session_file_name(&name) {
                continue;
            }
            let len = entry.metadata().map(|m| m.len()).unwrap_or(0);
            files.push((name, len));
        }

        files.sort_by(|a, b| a.0.cmp(&b.0));

        let mut json = String::with_capacity(128 + files.len() * 48);
        json.push_str(r#"{"status":"ok","count":"#);
        json.push_str(&files.len().to_string());
        json.push_str(r#","files":["#);
        for (i, (fname, flen)) in files.iter().enumerate() {
            if i > 0 {
                json.push(',');
            }
            json.push_str(&format!(r#"{{"name":"{}","size":{}}}"#, fname, flen));
        }
        json.push_str("]}");

        send_json_response(req, 200, &json)
    })?;

    // ==========================================
    // 路由 4: POST /api/record/start (开始录制)
    // ==========================================
    let auth_for_start = auth_store.clone();
    let ctrl_for_start = record_ctrl.clone();
    let tracker_for_start = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/record/start", Method::Post, move |req| {
        tracker_for_start.touch();
        let auth = auth_for_start.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let mut ctrl = ctrl_for_start.lock().unwrap();
        if !ctrl.is_recording {
            ctrl.request = Some(true);
            info!("Web command: Start recording requested");
        }

        send_json_response(req, 200, r#"{"status":"ok","message":"recording started"}"#)
    })?;

    // ==========================================
    // 路由 5: POST /api/record/stop (停止录制并封口)
    // ==========================================
    let auth_for_stop = auth_store.clone();
    let ctrl_for_stop = record_ctrl.clone();
    let tracker_for_stop = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/record/stop", Method::Post, move |req| {
        tracker_for_stop.touch();
        let auth = auth_for_stop.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let mut ctrl = ctrl_for_stop.lock().unwrap();
        if ctrl.is_recording {
            ctrl.request = Some(false);
            info!("Web command: Stop recording requested");
        }

        send_json_response(req, 200, r#"{"status":"ok","message":"recording stopped"}"#)
    })?;

    // ==========================================
    // 路由 6: GET /download?file=session_0001.mcap (文件流式分块下载)
    // ==========================================
    let auth_for_dl = auth_store.clone();
    let tracker_for_dl = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/download", Method::Get, move |req| {
        tracker_for_dl.touch();
        let auth = auth_for_dl.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let uri = req.uri();
        let file_param = uri.split_once("file=").map(|(_, f)| f.split('&').next().unwrap_or(""));

        let Some(rel_path) = file_param else {
            return send_json_response(req, 400, r#"{"status":"error","message":"missing file param"}"#);
        };

        let decoded_rel = url_decode(rel_path);

        if !is_session_file_name(&decoded_rel) {
            return send_json_response(req, 403, r#"{"status":"error","message":"invalid file path"}"#);
        }

        let full_path = format!("/sdcard/{}", decoded_rel);
        let Ok(mut file) = File::open(&full_path) else {
            return send_json_response(req, 404, r#"{"status":"error","message":"file not found"}"#);
        };

        let file_len = file.metadata().map(|m| m.len()).unwrap_or(0);
        let file_name = decoded_rel.split('/').last().unwrap_or("telemetry.mcap");

        let cd_header = format!("attachment; filename=\"{}\"", file_name);
        let len_str = file_len.to_string();
        let headers = [
            ("Content-Type", "application/octet-stream"),
            ("Content-Disposition", &cd_header),
            ("Content-Length", &len_str),
            ("Connection", "close"),
        ];

        let mut resp = req
            .into_response(200, Some("OK"), &headers)
            .map_err(|e| anyhow!("Failed to initiate download: {:?}", e))?;

        let mut chunk = [0u8; 2048];
        loop {
            let n = file.read(&mut chunk)?;
            if n == 0 {
                break;
            }
            resp.write_all(&chunk[..n])
                .map_err(|e| anyhow!("Failed to stream chunk: {:?}", e))?;
        }

        Ok(())
    })?;

    // ==========================================
    // 路由 7: POST /api/delete?file=session_0001.mcap (删除指定的录制文件)
    // ==========================================
    let auth_for_delete = auth_store.clone();
    let ctrl_for_delete = record_ctrl.clone();
    let tracker_for_delete = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/delete", Method::Post, move |req| {
        tracker_for_delete.touch();
        let auth = auth_for_delete.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }
        drop(auth);

        let file_param = req
            .uri()
            .split_once("file=")
            .map(|(_, f)| f.split('&').next().unwrap_or("").to_string());

        let Some(file_name) = file_param else {
            return send_json_response(req, 400, r#"{"status":"error","message":"missing file param"}"#);
        };

        let file_name = url_decode(&file_name);
        if !is_session_file_name(&file_name) {
            return send_json_response(req, 403, r#"{"status":"error","message":"invalid file path"}"#);
        }

        // 正在录制的文件不能删除，否则会破坏当前 MCAP 写入
        {
            let ctrl = ctrl_for_delete.lock().unwrap();
            if ctrl.is_recording && ctrl.current_session == file_name {
                return send_json_response(
                    req,
                    409,
                    r#"{"status":"error","message":"cannot delete active recording"}"#,
                );
            }
        }

        let full_path = format!("/sdcard/{}", file_name);
        match std::fs::remove_file(&full_path) {
            Ok(()) => {
                info!("Deleted recording file: {}", full_path);
                send_json_response(req, 200, r#"{"status":"ok","message":"file deleted"}"#)
            }
            Err(e) => {
                warn!("Failed to delete {}: {:#}", full_path, e);
                send_json_response(req, 500, r#"{"status":"error","message":"delete failed"}"#)
            }
        }
    })?;

    // ==========================================
    // 路由 8: POST /api/sta/config (热更新 STA WiFi 凭据)
    // ==========================================
    let auth_for_sta_cfg = auth_store.clone();
    let tracker_for_sta_cfg = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/sta/config", Method::Post, move |mut req| {
        tracker_for_sta_cfg.touch();
        let auth = auth_for_sta_cfg.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }
        drop(auth);

        let mut body = Vec::new();
        let mut buf = [0u8; 128];
        loop {
            let n = req.read(&mut buf).unwrap_or(0);
            if n == 0 {
                break;
            }
            body.extend_from_slice(&buf[..n]);
            if body.len() > 1024 {
                break;
            }
        }

        let body_str = String::from_utf8_lossy(&body);
        let mut ssid = None;
        let mut password = None;

        for pair in body_str.split('&') {
            if let Some((k, v)) = pair.split_once('=') {
                if k == "ssid" {
                    ssid = Some(url_decode(v));
                } else if k == "password" {
                    password = Some(url_decode(v));
                }
            }
        }

        let Some(ssid) = ssid else {
            return send_json_response(req, 400, r#"{"status":"error","message":"missing ssid"}"#);
        };
        let password = password.unwrap_or_default();

        tracker_for_sta_cfg.request_sta_reconfig(ssid, password);
        send_json_response(req, 200, r#"{"status":"ok","message":"sta credentials updated"}"#)
    })?;

    // ==========================================
    // 路由 9: POST /api/auth/password (修改或清除 Web 访问密码)
    // ==========================================
    let auth_for_auth_pwd = auth_store.clone();
    let tracker_for_auth_pwd = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/auth/password", Method::Post, move |mut req| {
        tracker_for_auth_pwd.touch();
        let mut auth = auth_for_auth_pwd.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let mut body = Vec::new();
        let mut buf = [0u8; 128];
        loop {
            let n = req.read(&mut buf).unwrap_or(0);
            if n == 0 {
                break;
            }
            body.extend_from_slice(&buf[..n]);
            if body.len() > 1024 {
                break;
            }
        }

        let body_str = String::from_utf8_lossy(&body);
        let mut password = None;

        for pair in body_str.split('&') {
            if let Some((k, v)) = pair.split_once('=') {
                if k == "password" {
                    password = Some(url_decode(v));
                }
            }
        }

        let Some(pwd) = password else {
            return send_json_response(req, 400, r#"{"status":"error","message":"missing password"}"#);
        };

        if pwd.is_empty() {
            let _ = auth.clear_password();
            return send_json_response(req, 200, r#"{"status":"ok","message":"password cleared (open mode)"}"#);
        }

        if pwd.len() < 8 {
            return send_json_response(req, 400, r#"{"status":"error","message":"password must be at least 8 characters"}"#);
        }

        if let Err(e) = auth.set_password(&pwd) {
            return send_json_response(req, 500, &format!(r#"{{"status":"error","message":"{:#}"}}"#, e));
        }

        send_json_response(req, 200, r#"{"status":"ok","message":"password updated"}"#)
    })?;

    // ==========================================
    // 路由 10: POST /api/wifi/off (手动请求关闭 WiFi 射频以节省电量)
    // ==========================================
    let auth_for_wifi_off = auth_store.clone();
    let tracker_for_wifi_off = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/wifi/off", Method::Post, move |req| {
        let auth = auth_for_wifi_off.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        info!("Web command: Manual WiFi shutdown requested");
        tracker_for_wifi_off.request_shutdown();
        send_json_response(req, 200, r#"{"status":"ok","message":"wifi shutting down"}"#)
    })?;

    // ==========================================
    // 路由 11: POST /api/heartbeat (客户端心跳保活)
    // ==========================================
    let auth_for_heartbeat = auth_store.clone();
    let heartbeat_seen_for_handler = heartbeat_seen.clone();
    server.fn_handler::<anyhow::Error, _>("/api/heartbeat", Method::Post, move |req| {
        let auth = auth_for_heartbeat.lock().unwrap();
        if !auth.is_authorized(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }
        drop(auth);

        heartbeat_seen_for_handler.store(true, Ordering::Relaxed);
        send_json_response(req, 200, r#"{"status":"ok","message":"heartbeat received"}"#)
    })?;

    info!("HTTP API server listening on port 80");
    Ok(server)
}

fn send_json_response<C: embedded_svc::http::server::Connection>(
    req: Request<C>,
    status: u16,
    json: &str,
) -> anyhow::Result<()> {
    let headers = [
        ("Content-Type", "application/json"),
        ("Access-Control-Allow-Origin", "*"),
        ("Connection", "close"),
    ];
    let mut resp = req
        .into_response(status, Some("OK"), &headers)
        .map_err(|e| anyhow!("Failed to initiate JSON response: {:?}", e))?;
    resp.write_all(json.as_bytes())
        .map_err(|e| anyhow!("Failed to write JSON body: {:?}", e))?;
    Ok(())
}

fn send_unauthorized_response<C: embedded_svc::http::server::Connection>(
    req: Request<C>,
) -> anyhow::Result<()> {
    let headers = [
        ("Content-Type", "application/json"),
        ("WWW-Authenticate", "Basic realm=\"Monad-ESP32S3 API\""),
        ("Access-Control-Allow-Origin", "*"),
        ("Connection", "close"),
    ];
    let mut resp = req
        .into_response(401, Some("Unauthorized"), &headers)
        .map_err(|e| anyhow!("Failed to initiate 401 response: {:?}", e))?;
    resp.write_all(r#"{"status":"error","message":"unauthorized"}"#.as_bytes())
        .map_err(|e| anyhow!("Failed to write 401 body: {:?}", e))?;
    Ok(())
}

fn url_decode(s: &str) -> String {
    let mut result = String::with_capacity(s.len());
    let mut bytes = s.bytes();
    while let Some(b) = bytes.next() {
        if b == b'%' {
            if let (Some(h1), Some(h2)) = (bytes.next(), bytes.next()) {
                if let Ok(val) = u8::from_str_radix(&format!("{}{}", h1 as char, h2 as char), 16) {
                    result.push(val as char);
                    continue;
                }
            }
        } else if b == b'+' {
            result.push(' ');
        } else {
            result.push(b as char);
        }
    }
    result
}

/// 仅允许访问 SD 卡根目录下形如 session_0001.mcap 的录制文件，防止路径穿越
fn is_session_file_name(name: &str) -> bool {
    let Some(id) = name
        .strip_prefix("session_")
        .and_then(|s| s.strip_suffix(".mcap"))
    else {
        return false;
    };

    !id.is_empty() && id.bytes().all(|b| b.is_ascii_digit())
}