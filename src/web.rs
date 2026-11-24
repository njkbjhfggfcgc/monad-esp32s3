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
use embedded_svc::wifi::{AccessPointConfiguration, AuthMethod, ClientConfiguration, Configuration};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::modem::WifiModem;
use esp_idf_svc::http::server::{Configuration as HttpServerConfig, EspHttpServer};
use esp_idf_svc::nvs::{EspDefaultNvs, EspDefaultNvsPartition};
use esp_idf_svc::wifi::{BlockingWifi, EspWifi};
use log::{info, warn};

use crate::mdns::{MdnsManager, MDNS_DOMAIN};

pub const DEFAULT_USERNAME: &str = "user";
pub const AP_SSID: &str = "Monad-ESP32S3";

/// STA 默认热点连接凭据（首次开机写入 NVS 持久化）
pub const DEFAULT_STA_SSID: &str = "201";
pub const DEFAULT_STA_PASS: &str = "12345678";

/// 户外移动采集低功耗配置
pub const WIFI_TIMEOUT_SECS: u64 = 60; // 无 Web 操作 60 秒 (1分钟) 自动关闭 WiFi AP 射频

// WiFi AP / HTTP 服务器开机默认关闭，仅由双击 GPIO42 按键手动开启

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
}

impl AuthStore {
    pub fn new(partition: EspDefaultNvsPartition) -> Result<Self> {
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

        Ok(Self {
            nvs,
            cached_password,
            cached_sta_ssid,
            cached_sta_pass,
        })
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

    /// 检查是否已经完成初次用户注册
    pub fn is_registered(&self) -> bool {
        self.cached_password.is_some()
    }

    /// 获取已保存的用户密码
    pub fn get_password(&self) -> Option<String> {
        self.cached_password.clone()
    }

    /// 首次注册保存密码并持久化至 NVS
    pub fn set_password(&mut self, password: &str) -> Result<()> {
        let trimmed = password.trim();
        if trimmed.len() < 8 {
            return Err(anyhow!("Password must be at least 8 characters (WPA2 requirement)"));
        }
        self.nvs
            .set_str("password", trimmed)
            .context("Failed to store password into NVS")?;
        self.cached_password = Some(trimmed.to_string());
        info!("User 'user' registered successfully. Credentials committed to NVS.");
        Ok(())
    }

    /// 清除密码，恢复为未配置状态 (Open Mode)
    pub fn clear_password(&mut self) -> Result<()> {
        let _ = self.nvs.remove("password");
        self.cached_password = None;
        info!("User password cleared from NVS. System reset to open mode.");
        Ok(())
    }

    /// 校验 HTTP Basic Auth 认证请求头
    pub fn verify_auth(&self, auth_header: Option<&str>) -> bool {
        let Some(stored_pass) = &self.cached_password else {
            return false;
        };

        let Some(header) = auth_header else {
            return false;
        };

        let trimmed = header.trim();
        if !trimmed.starts_with("Basic ") {
            return false;
        }

        let b64 = &trimmed[6..].trim();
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
    reconfig_password: Arc<Mutex<Option<String>>>,
    reconfig_sta: Arc<Mutex<Option<(String, String)>>>,
}

impl ActivityTracker {
    pub fn new() -> Self {
        Self {
            last_activity_secs: Arc::new(AtomicU32::new(monotonic_secs())),
            shutdown_requested: Arc::new(AtomicBool::new(false)),
            reconfig_password: Arc::new(Mutex::new(None)),
            reconfig_sta: Arc::new(Mutex::new(None)),
        }
    }

    /// 收到任何 HTTP 请求时刷新活跃时间
    #[inline]
    pub fn touch(&self) {
        self.last_activity_secs.store(monotonic_secs(), Ordering::Relaxed);
    }

    /// 请求立即关闭 WiFi AP 射频
    #[inline]
    pub fn request_shutdown(&self) {
        self.shutdown_requested.store(true, Ordering::Relaxed);
    }

    /// 检查并重置立即关闭请求
    #[inline]
    pub fn take_shutdown_request(&self) -> bool {
        self.shutdown_requested.swap(false, Ordering::Relaxed)
    }

    /// 请求重设热点密码为 WPA2
    #[inline]
    pub fn request_reconfig(&self, password: String) {
        let mut guard = self.reconfig_password.lock().unwrap();
        *guard = Some(password);
    }

    /// 提取待重设的密码
    #[inline]
    pub fn take_reconfig(&self) -> Option<String> {
        let mut guard = self.reconfig_password.lock().unwrap();
        guard.take()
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

/// WiFi SoftAP 配置辅助函数
pub fn configure_ap(
    wifi: &mut BlockingWifi<EspWifi<'static>>,
    password: Option<&str>,
) -> Result<()> {
    let ap_config = match password {
        Some(pwd) if pwd.len() >= 8 => AccessPointConfiguration {
            ssid: AP_SSID.try_into().unwrap(),
            channel: 1,
            auth_method: AuthMethod::WPA2Personal,
            password: pwd.try_into().unwrap(),
            max_connections: 4,
            ..Default::default()
        },
        _ => AccessPointConfiguration {
            ssid: AP_SSID.try_into().unwrap(),
            channel: 1,
            auth_method: AuthMethod::None,
            max_connections: 4,
            ..Default::default()
        },
    };

    wifi.set_configuration(&Configuration::AccessPoint(ap_config))
        .context("Failed to configure WiFi AP")?;
    Ok(())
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

/// WiFi 工作模式枚举（系统在任意时刻 AP 与 STA 仅开启其中一种）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WifiMode {
    Ap,
    Sta,
}

/// WiFi 运行时状态快照（供 Web API 轮询展示）
#[derive(Debug, Clone)]
pub struct WifiStatusInfo {
    pub mode: WifiMode,
    pub is_active: bool,
    pub sta_ssid: String,
    pub sta_ip: Option<String>,
    pub sta_connected: bool,
    pub mdns_domain: &'static str,
}

/// 综合 WiFi 与 HTTP 服务器生命周期管理器
pub struct WifiManager {
    wifi: BlockingWifi<EspWifi<'static>>,
    server: Option<EspHttpServer<'static>>,
    auth_store: Arc<Mutex<AuthStore>>,
    record_ctrl: Arc<Mutex<RecordControl>>,
    tracker: ActivityTracker,
    mode: WifiMode,
    is_active: bool,
    timeout_secs: u64,
    status_info: Arc<Mutex<WifiStatusInfo>>,
    last_sta_connect_attempt: Instant,
    mdns: MdnsManager,
}

impl WifiManager {
    pub fn new(
        wifi: BlockingWifi<EspWifi<'static>>,
        auth_store: Arc<Mutex<AuthStore>>,
        record_ctrl: Arc<Mutex<RecordControl>>,
        tracker: ActivityTracker,
        timeout_secs: u64,
        initial_mode: WifiMode,
    ) -> (Self, Arc<Mutex<WifiStatusInfo>>) {
        let (initial_ssid, _) = auth_store.lock().unwrap().get_sta_credentials();
        let status_info = Arc::new(Mutex::new(WifiStatusInfo {
            mode: initial_mode,
            is_active: false,
            sta_ssid: initial_ssid,
            sta_ip: None,
            sta_connected: false,
            mdns_domain: MDNS_DOMAIN,
        }));

        let mgr = Self {
            wifi,
            server: None,
            auth_store,
            record_ctrl,
            tracker,
            mode: initial_mode,
            is_active: false,
            timeout_secs,
            status_info: status_info.clone(),
            last_sta_connect_attempt: Instant::now(),
            mdns: MdnsManager::new(),
        };

        (mgr, status_info)
    }

    /// 当前 WiFi 模式
    pub fn mode(&self) -> WifiMode {
        self.mode
    }

    /// 当前 WiFi 与 Web 服务是否开启
    pub fn is_active(&self) -> bool {
        self.is_active
    }

    /// 切换工作模式 (AP 与 STA 互斥)
    pub fn switch_mode(&mut self, new_mode: WifiMode) -> Result<()> {
        if self.mode == new_mode && self.is_active {
            return Ok(());
        }

        info!("Switching WiFi mode: {:?} -> {:?}", self.mode, new_mode);
        let was_active = self.is_active;
        if was_active {
            self.stop()?;
        }
        self.mode = new_mode;
        if was_active || new_mode == WifiMode::Sta {
            self.start()?;
        }
        Ok(())
    }

    /// 开启 WiFi 射频并启动 HTTP Web 服务器
    pub fn start(&mut self) -> Result<()> {
        if self.is_active {
            self.tracker.touch();
            return Ok(());
        }

        match self.mode {
            WifiMode::Sta => self.start_sta()?,
            WifiMode::Ap => self.start_ap()?,
        }

        Ok(())
    }

    fn start_sta(&mut self) -> Result<()> {
        let (ssid, pass) = {
            let auth = self.auth_store.lock().unwrap();
            auth.get_sta_credentials()
        };

        info!("Starting WiFi in STA mode (SSID: '{}')...", ssid);
        configure_sta(&mut self.wifi, &ssid, &pass)?;

        self.wifi.start().context("Failed to start WiFi hardware for STA")?;

        let mut connected = false;
        let mut ip_str = None;

        info!("Connecting to WiFi network '{}'...", ssid);
        match self.wifi.connect() {
            Ok(()) => {
                info!("STA associated with AP '{}', waiting for DHCP IP...", ssid);
                match self.wifi.wait_netif_up() {
                    Ok(()) => {
                        connected = true;
                        if let Ok(info) = self.wifi.wifi().sta_netif().get_ip_info() {
                            let ip = info.ip.to_string();
                            info!("==================================================");
                            info!("🌐 [STA Server] WiFi STA Connected Successfully!");
                            info!("SSID       : '{}'", ssid);
                            info!("IP Address : http://{}", ip);
                            info!("Mode       : Always Online (No Auto-Shutdown)");
                            info!("==================================================");
                            ip_str = Some(ip);
                        }
                    }
                    Err(e) => {
                        warn!("DHCP lease acquisition timed out: {:#}. Will retry in background.", e);
                    }
                }
            }
            Err(e) => {
                warn!("Initial WiFi STA connection failed: {:#}. Server will stay online and retry.", e);
            }
        }

        self.last_sta_connect_attempt = Instant::now();

        let server = start_web_server(
            self.auth_store.clone(),
            self.record_ctrl.clone(),
            self.tracker.clone(),
            self.timeout_secs,
            self.status_info.clone(),
        ).context("Failed to start HTTP server")?;

        self.server = Some(server);
        self.is_active = true;
        self.tracker.touch();

        // 启动 mDNS 局域网服务广播 (http://monad.local)
        if let Err(e) = self.mdns.start(80) {
            warn!("Could not start mDNS responder: {:#}", e);
        }

        {
            let mut s = self.status_info.lock().unwrap();
            s.mode = WifiMode::Sta;
            s.is_active = true;
            s.sta_ssid = ssid;
            s.sta_ip = ip_str;
            s.sta_connected = connected;
        }

        Ok(())
    }

    fn start_ap(&mut self) -> Result<()> {
        let initial_password = {
            let auth = self.auth_store.lock().unwrap();
            auth.get_password()
        };

        info!("Starting WiFi in SoftAP mode (SSID: '{}')...", AP_SSID);
        configure_ap(&mut self.wifi, initial_password.as_deref())?;

        self.wifi.start().context("Failed to start WiFi hardware for SoftAP")?;
        self.wifi.wait_netif_up().context("Failed to wait for AP netif UP")?;

        let server = start_web_server(
            self.auth_store.clone(),
            self.record_ctrl.clone(),
            self.tracker.clone(),
            self.timeout_secs,
            self.status_info.clone(),
        ).context("Failed to start HTTP server")?;

        self.server = Some(server);
        self.is_active = true;
        self.tracker.touch();

        // 启动 mDNS 局域网服务广播 (http://monad.local)
        if let Err(e) = self.mdns.start(80) {
            warn!("Could not start mDNS responder: {:#}", e);
        }

        {
            let mut s = self.status_info.lock().unwrap();
            s.mode = WifiMode::Ap;
            s.is_active = true;
            s.sta_ip = None;
            s.sta_connected = false;
        }

        info!("==================================================");
        info!("📡 [AP Server] WiFi SoftAP Activated!");
        info!("SSID       : '{}'", AP_SSID);
        info!("IP Address : http://192.168.71.1 或 http://{}", MDNS_DOMAIN);
        info!("Auto-Sleep : {}s inactivity timeout active.", self.timeout_secs);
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

    /// 重设热点密码为 WPA2 (仅在 AP 模式有效)
    pub fn reconfigure_password(&mut self, password: &str) -> Result<()> {
        if self.mode == WifiMode::Ap {
            configure_ap(&mut self.wifi, Some(password))?;
            info!("WiFi AP reconfigured with WPA2 password: {}", password);
        }
        Ok(())
    }

    /// 重置密码并恢复为免密开放模式 (供长按按键调用)
    pub fn reset_password_and_open(&mut self) -> Result<()> {
        info!("Resetting password to Open Mode (button long press)...");
        if let Ok(mut auth) = self.auth_store.lock() {
            let _ = auth.clear_password();
        }
        if self.mode == WifiMode::Ap {
            configure_ap(&mut self.wifi, None)?;
        }
        if !self.is_active {
            self.start()?;
        }
        self.tracker.touch();
        info!("==================================================");
        info!("🔑 Password reset complete. Web Console reset to open mode.");
        info!("==================================================");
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
            if self.mode == WifiMode::Sta && self.is_active {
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

        // 3. AP 模式处理逻辑
        if self.mode == WifiMode::Ap {
            if !self.is_active {
                return Ok(());
            }

            if let Some(pwd) = self.tracker.take_reconfig() {
                if let Err(e) = self.reconfigure_password(&pwd) {
                    warn!("Failed to apply new AP password: {:#}", e);
                }
            }

            if self.tracker.is_timed_out(self.timeout_secs) {
                info!(
                    "⏱️ Inactivity timeout ({}s) reached. Shutting down WiFi AP to save power.",
                    self.timeout_secs
                );
                self.stop()?;
            }
            return Ok(());
        }

        // 4. STA 模式处理逻辑：若处于激活状态则保持在线并自动重连
        if self.mode == WifiMode::Sta {
            if !self.is_active {
                // WiFi 处于待机休眠阶段（等待蓝牙唤醒），保持完全静默，不争夺 2.4GHz 射频资源
                return Ok(());
            }

            let is_connected = self.wifi.is_connected().unwrap_or(false);
            if !is_connected {
                // 每隔 10 秒尝试重连一次
                if self.last_sta_connect_attempt.elapsed() >= Duration::from_secs(10) {
                    self.last_sta_connect_attempt = Instant::now();
                    let (ssid, _) = self.auth_store.lock().unwrap().get_sta_credentials();
                    info!("[STA Server] WiFi disconnected. Attempting to reconnect to '{}'...", ssid);
                    let _ = self.wifi.connect();
                    let _ = self.wifi.wait_netif_up();
                }
                let mut s = self.status_info.lock().unwrap();
                s.sta_connected = false;
                s.sta_ip = None;
            } else {
                let mut s = self.status_info.lock().unwrap();
                s.sta_connected = true;
                if s.sta_ip.is_none() {
                    if let Ok(info) = self.wifi.wifi().sta_netif().get_ip_info() {
                        if !info.ip.is_unspecified() {
                            let ip = info.ip.to_string();
                            info!("🌐 [STA Server] IP acquired: http://{}", ip);
                            s.sta_ip = Some(ip);
                        }
                    }
                }
            }
        }

        Ok(())
    }
}

/// 启动嵌入式 HTTP Web 服务器
pub fn start_web_server(
    auth_store: Arc<Mutex<AuthStore>>,
    record_ctrl: Arc<Mutex<RecordControl>>,
    tracker: ActivityTracker,
    timeout_secs: u64,
    wifi_status: Arc<Mutex<WifiStatusInfo>>,
) -> Result<EspHttpServer<'static>> {
    let server_config = HttpServerConfig {
        stack_size: 12288,
        max_uri_handlers: 14,
        ..Default::default()
    };

    let mut server = EspHttpServer::new(&server_config)
        .context("Failed to start EspHttpServer")?;

    // ==========================================
    // 路由 1: GET / (根路径: 注册页面 或 文件管理控制台 - 零堆流式响应)
    // ==========================================
    let auth_for_root = auth_store.clone();
    let tracker_for_root = tracker.clone();
    server.fn_handler("/", Method::Get, move |req| {
        tracker_for_root.touch();
        let auth = auth_for_root.lock().unwrap();

        if !auth.is_registered() {
            let html = render_register_page(None);
            return send_html_response(req, 200, "OK", &html);
        }

        let auth_hdr = req.header("Authorization");
        if !auth.verify_auth(auth_hdr) {
            return send_unauthorized_response(req);
        }

        send_dashboard_response(req)
    })?;

    // ==========================================
    // 路由 2: POST /setup (初次密码设置与激活)
    // ==========================================
    let auth_for_setup = auth_store.clone();
    let tracker_for_setup = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/setup", Method::Post, move |mut req| {
        tracker_for_setup.touch();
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
            let html = render_register_page(Some("请输入有效密码！"));
            return send_html_response(req, 400, "Bad Request", &html);
        };

        if pwd.len() < 8 {
            let html = render_register_page(Some("密码长度必须至少为 8 位 (满足 WiFi WPA2 规范)！"));
            return send_html_response(req, 400, "Bad Request", &html);
        }

        {
            let mut auth = auth_for_setup.lock().unwrap();
            if let Err(e) = auth.set_password(&pwd) {
                let html = render_register_page(Some(&format!("保存密码失败: {:#}", e)));
                return send_html_response(req, 500, "Internal Error", &html);
            }
        }

        // 登记热点 WPA2 密码重设请求给 WifiManager
        tracker_for_setup.request_reconfig(pwd.clone());

        // 发送成功页面给浏览器
        let html = render_setup_success_page(&pwd);
        let _ = send_html_response(req, 200, "OK", &html);

        Ok(())
    })?;

    // ==========================================
    // 路由 3: POST /api/record/start (开始录制)
    // ==========================================
    let auth_for_start = auth_store.clone();
    let ctrl_for_start = record_ctrl.clone();
    let tracker_for_start = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/record/start", Method::Post, move |req| {
        tracker_for_start.touch();
        let auth = auth_for_start.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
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
    // 路由 4: POST /api/record/stop (停止录制并封口)
    // ==========================================
    let auth_for_stop = auth_store.clone();
    let ctrl_for_stop = record_ctrl.clone();
    let tracker_for_stop = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/record/stop", Method::Post, move |req| {
        tracker_for_stop.touch();
        let auth = auth_for_stop.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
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
    // 路由 5: GET /api/status (查询状态与剩余倒计时)
    // ==========================================
    let auth_for_status = auth_store.clone();
    let ctrl_for_status = record_ctrl.clone();
    let tracker_for_status = tracker.clone();
    let wifi_status_for_status = wifi_status.clone();
    server.fn_handler::<anyhow::Error, _>("/api/status", Method::Get, move |req| {
        tracker_for_status.touch();
        let auth = auth_for_status.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let ctrl = ctrl_for_status.lock().unwrap();
        let wifi_info = wifi_status_for_status.lock().unwrap();
        let remaining_s = if wifi_info.mode == WifiMode::Sta {
            0
        } else {
            tracker_for_status.remaining_secs(timeout_secs)
        };

        let mode_str = match wifi_info.mode {
            WifiMode::Ap => "ap",
            WifiMode::Sta => "sta",
        };

        let json = format!(
            r#"{{"recording":{},"session":"{}","frames":{},"mode":"{}","sta_ssid":"{}","sta_ip":"{}","sta_connected":{},"mdns":"{}","wifi_remaining_s":{},"wifi_timeout_s":{}}}"#,
            ctrl.is_recording,
            ctrl.current_session,
            ctrl.frames_recorded,
            mode_str,
            wifi_info.sta_ssid,
            wifi_info.sta_ip.as_deref().unwrap_or(""),
            wifi_info.sta_connected,
            wifi_info.mdns_domain,
            remaining_s,
            if wifi_info.mode == WifiMode::Sta { 0 } else { timeout_secs }
        );

        send_json_response(req, 200, &json)
    })?;

    // ==========================================
    // 路由 6: POST /api/wifi/off (网页端请求立即关闭 WiFi 节电)
    // ==========================================
    let auth_for_wifi_off = auth_store.clone();
    let tracker_for_wifi_off = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/wifi/off", Method::Post, move |req| {
        let auth = auth_for_wifi_off.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        info!("Web command: Manual WiFi AP shutdown requested");
        tracker_for_wifi_off.request_shutdown();
        send_json_response(req, 200, r#"{"status":"ok","message":"WiFi AP shutting down"}"#)
    })?;

    // ==========================================
    // 路由 7: GET /download (文件安全分块流式下载)
    // ==========================================
    let auth_for_dl = auth_store.clone();
    let tracker_for_dl = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/download", Method::Get, move |req| {
        tracker_for_dl.touch();
        let auth = auth_for_dl.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let uri = req.uri();
        let file_param = uri.split_once("file=").map(|(_, f)| f.split('&').next().unwrap_or(""));

        let Some(rel_path) = file_param else {
            return send_html_response(req, 400, "Bad Request", "<h3>缺少 file 参数</h3>");
        };

        let decoded_rel = url_decode(rel_path);

        if !is_session_file_name(&decoded_rel) {
            return send_html_response(req, 403, "Forbidden", "<h3>非法文件路径访问！</h3>");
        }

        let full_path = format!("/sdcard/{}", decoded_rel);
        let Ok(mut file) = File::open(&full_path) else {
            return send_html_response(req, 404, "Not Found", "<h3>文件未找到或 SD 卡未挂载</h3>");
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
    // 路由 8: POST /api/delete?file=session_0001.mcap (删除指定的录制文件)
    // ==========================================
    let auth_for_delete = auth_store.clone();
    let ctrl_for_delete = record_ctrl.clone();
    let tracker_for_delete = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/delete", Method::Post, move |req| {
        tracker_for_delete.touch();
        let auth = auth_for_delete.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }
        drop(auth);

        let file_param = req
            .uri()
            .split_once("file=")
            .map(|(_, f)| f.split('&').next().unwrap_or("").to_string());

        let Some(file_name) = file_param else {
            return send_json_response(req, 400, r#"{"status":"error","message":"missing file"}"#);
        };

        let file_name = url_decode(&file_name);
        if !is_session_file_name(&file_name) {
            return send_json_response(req, 403, r#"{"status":"error","message":"invalid file"}"#);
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
    // 路由 9: POST /api/sta/config (热更新 STA WiFi 凭据)
    // ==========================================
    let auth_for_sta_cfg = auth_store.clone();
    let tracker_for_sta_cfg = tracker.clone();
    server.fn_handler::<anyhow::Error, _>("/api/sta/config", Method::Post, move |mut req| {
        tracker_for_sta_cfg.touch();
        let auth = auth_for_sta_cfg.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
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

    info!("HTTP server listening on port 80");
    Ok(server)
}

fn send_html_response<C: embedded_svc::http::server::Connection>(
    req: Request<C>,
    status: u16,
    message: &str,
    html: &str,
) -> anyhow::Result<()> {
    let headers = [
        ("Content-Type", "text/html; charset=utf-8"),
        ("Connection", "close"),
    ];
    let mut resp = req
        .into_response(status, Some(message), &headers)
        .map_err(|e| anyhow!("Failed to initiate response: {:?}", e))?;
    resp.write_all(html.as_bytes())
        .map_err(|e| anyhow!("Failed to write response body: {:?}", e))?;
    Ok(())
}

fn send_json_response<C: embedded_svc::http::server::Connection>(
    req: Request<C>,
    status: u16,
    json: &str,
) -> anyhow::Result<()> {
    let headers = [
        ("Content-Type", "application/json"),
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
        ("Content-Type", "text/html; charset=utf-8"),
        ("WWW-Authenticate", "Basic realm=\"Monad-ESP32S3 Storage\""),
        ("Connection", "close"),
    ];
    let mut resp = req
        .into_response(401, Some("Unauthorized"), &headers)
        .map_err(|e| anyhow!("Failed to initiate 401 response: {:?}", e))?;
    resp.write_all("<h3>401 Unauthorized: 请输入用户名 'user' 和您设置的密码以访问。</h3>".as_bytes())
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

/// 渲染初次注册设置页面
fn render_register_page(error_msg: Option<&str>) -> String {
    let err_block = match error_msg {
        Some(e) => format!("<div style='color:#e74c3c;margin-bottom:15px;font-weight:bold;'>⚠️ {}</div>", e),
        None => String::new(),
    };

    format!(
        r#"<!DOCTYPE html>
<html>
<head>
  <meta charset='utf-8'>
  <meta name='viewport' content='width=device-width, initial-scale=1'>
  <title>设备初次激活 / Initial Setup / 初期設定</title>
  <style>
    body {{ font-family: -apple-system, sans-serif; background: #f0f2f5; display: flex; justify-content: center; align-items: center; min-height: 100vh; margin: 0; }}
    .card {{ background: white; padding: 30px; border-radius: 12px; box-shadow: 0 4px 20px rgba(0,0,0,0.08); width: 100%; max-width: 440px; }}
    h2 {{ margin-top: 0; color: #1a1a1a; }}
    .hint {{ color: #555; font-size: 14px; margin-bottom: 20px; line-height: 1.5; }}
    label {{ font-size: 14px; font-weight: 600; color: #444; display: block; margin-bottom: 6px; }}
    input {{ width: 100%; padding: 12px; border: 1px solid #ccc; border-radius: 6px; font-size: 16px; margin-bottom: 16px; box-sizing: border-box; }}
    input[readonly] {{ background: #f5f5f5; color: #777; }}
    button {{ width: 100%; padding: 12px; background: #3498db; color: white; border: none; border-radius: 6px; font-size: 16px; font-weight: bold; cursor: pointer; }}
    button:hover {{ background: #2980b9; }}
    .lang-bar {{ display: flex; justify-content: flex-end; gap: 8px; margin-bottom: 15px; }}
    .lang-btn {{ background: #eee; border: none; padding: 4px 10px; border-radius: 4px; cursor: pointer; font-size: 12px; }}
    .lang-btn.active {{ background: #3498db; color: white; }}
  </style>
</head>
<body>
  <div class='card'>
    <div class='lang-bar'>
      <button class='lang-btn active' onclick="setLang('zh')">中文</button>
      <button class='lang-btn' onclick="setLang('en')">English</button>
      <button class='lang-btn' onclick="setLang('ja')">日本語</button>
    </div>
    <h2 id='t-title'>🚀 初次接入设备注册</h2>
    <div class='hint' id='t-hint'>
      欢迎连接 Monad-ESP32S3！当前设备处于开放模式，请立即为默认唯一用户设置安全密码。<br>
      <strong>注意：该密码将同时用于 Web 登录以及 WiFi 热点连接（至少 8 位）。</strong>
    </div>
    {}
    <form action='/setup' method='POST'>
      <label id='t-u-label'>用户名 (固定)</label>
      <input type='text' value='user' readonly>
      <label id='t-p-label'>设置密码 (至少 8 位)</label>
      <input type='password' name='password' minlength='8' placeholder='至少 8 位密码' required autofocus>
      <button type='submit' id='t-btn'>确认激活并保存凭据</button>
    </form>
  </div>
  <script>
    const i18n = {{
      zh: {{
        title: "🚀 初次接入设备注册",
        hint: "欢迎连接 Monad-ESP32S3！当前设备处于开放模式，请立即为默认唯一用户设置安全密码。<br><strong>注意：该密码将同时用于 Web 登录以及 WiFi 热点连接（至少 8 位）。</strong>",
        u_label: "用户名 (固定)",
        p_label: "设置密码 (至少 8 位)",
        btn: "确认激活并保存凭据"
      }},
      en: {{
        title: "🚀 Initial Device Setup",
        hint: "Welcome to Monad-ESP32S3! The device is currently in open mode. Please set a secure password for the single default user.<br><strong>Note: This password will be used for Web login and WiFi AP connection (min 8 chars).</strong>",
        u_label: "Username (Fixed)",
        p_label: "Set Password (min 8 chars)",
        btn: "Activate & Save Credentials"
      }},
      ja: {{
        title: "🚀 初回デバイス設定",
        hint: "Monad-ESP32S3 へようこそ！現在オープンモードです。単一デフォルトユーザーの安全なパスワードを設定してください。<br><strong>注：このパスワードは Web ログインおよび WiFi AP 接続の両方に使用されます（8文字以上）。</strong>",
        u_label: "ユーザー名 (固定)",
        p_label: "パスワード設定 (8文字以上)",
        btn: "有効化して資格情報を保存"
      }}
    }};
    function setLang(lang) {{
      document.querySelectorAll('.lang-btn').forEach(b => b.classList.remove('active'));
      event.target.classList.add('active');
      const t = i18n[lang];
      document.getElementById('t-title').innerText = t.title;
      document.getElementById('t-hint').innerHTML = t.hint;
      document.getElementById('t-u-label').innerText = t.u_label;
      document.getElementById('t-p-label').innerText = t.p_label;
      document.getElementById('t-btn').innerText = t.btn;
    }}
  </script>
</body>
</html>"#,
        err_block
    )
}

/// 渲染注册成功提示页面
fn render_setup_success_page(password: &str) -> String {
    format!(
        r#"<!DOCTYPE html>
<html>
<head>
  <meta charset='utf-8'>
  <meta name='viewport' content='width=device-width, initial-scale=1'>
  <title>激活成功 / Setup Success</title>
  <style>
    body {{ font-family: -apple-system, sans-serif; background: #f0f2f5; display: flex; justify-content: center; align-items: center; min-height: 100vh; margin: 0; }}
    .card {{ background: white; padding: 30px; border-radius: 12px; box-shadow: 0 4px 20px rgba(0,0,0,0.08); width: 100%; max-width: 440px; text-align: center; }}
    h2 {{ color: #27ae60; margin-top: 0; }}
    p {{ color: #555; line-height: 1.6; font-size: 15px; }}
    .badge {{ background: #e8f8f5; border: 1px solid #a3e4d7; color: #16a085; padding: 12px; border-radius: 8px; font-family: monospace; font-size: 15px; margin: 15px 0; text-align: left; }}
    .btn {{ display: inline-block; padding: 12px 24px; background: #3498db; color: white; text-decoration: none; border-radius: 6px; font-weight: bold; margin-top: 15px; }}
  </style>
</head>
<body>
  <div class='card'>
    <h2>✅ 注册成功 / Setup Complete</h2>
    <p>密码已安全存入 NVS。WiFi 热点即将应用 WPA2 加密：</p>
    <div class='badge'>
      • <strong>用户名 / User</strong>: user<br>
      • <strong>密码 / Password</strong>: {}<br>
      • <strong>WiFi SSID</strong>: Monad-ESP32S3
    </div>
    <p>若手机/电脑断开热点，请在 WiFi 设置中<strong>“忽略旧热点并用新密码连接”</strong>，然后访问控制台。</p>
    <a href='/' class='btn'>进入控制台 / Enter Dashboard</a>
  </div>
</body>
</html>"#,
        password
    )
}

/// 格式化适配器：允许 write!() 直接将格式化结果分块写入 HTTP 响应流，零堆内存分配
struct RespWriter<'a, W> {
    writer: &'a mut W,
}

impl<'a, W: EmbedWrite> std::fmt::Write for RespWriter<'a, W> {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        self.writer.write_all(s.as_bytes()).map_err(|_| std::fmt::Error)
    }
}

/// 流式遍历 SD 卡根目录下的 session_XXXX.mcap 文件并直接写入 HTTP 响应流 (彻底消灭几十KB大字符串堆分配)
fn stream_file_list<W: EmbedWrite>(writer: &mut W) -> anyhow::Result<()> {
    use std::fmt::Write as FmtWrite;
    let mut w = RespWriter { writer };

    let mut session_files: Vec<(String, u64)> = Vec::new();
    if let Ok(entries) = std::fs::read_dir("/sdcard") {
        for entry in entries.flatten() {
            let Ok(name) = entry.file_name().into_string() else {
                continue;
            };
            if !is_session_file_name(&name) {
                continue;
            }
            let len = entry.metadata().map(|m| m.len()).unwrap_or(0);
            session_files.push((name, len));
        }
    }

    if session_files.is_empty() {
        w.writer
            .write_all("<div class='empty-card i18n-no-files'>当前 SD 卡暂无录制文件。</div>".as_bytes())
            .map_err(|e| anyhow!("Failed to write empty card: {:?}", e))?;
        return Ok(());
    }

    session_files.sort_by(|a, b| a.0.cmp(&b.0));

    w.writer
        .write_all("<div class='session-box'><h3>📁 <span class='i18n-session'>录制文件</span></h3><ul class='file-list'>".as_bytes())
        .map_err(|e| anyhow!("Failed to write session header: {:?}", e))?;

    for (fname, flen) in session_files {
        let size_str = format_size(flen);
        write!(
            w,
            r#"<li><span class='fname'>📄 {}</span><span class='fsize'>{}</span><span class='file-actions'><a class='dl-btn' href='/download?file={}'><span class='i18n-dl'>⬇️ 下载</span></a><button class='del-btn' type='button' data-file='{}' onclick="deleteFile(event, '{}')"><span class='i18n-del'>🗑️ 删除</span></button></span></li>"#,
            fname, size_str, fname, fname, fname
        ).map_err(|e| anyhow!("Failed to write file row: {:?}", e))?;
    }

    w.writer
        .write_all(b"</ul></div>")
        .map_err(|e| anyhow!("Failed to close session box: {:?}", e))?;

    Ok(())
}

/// 零堆内存分配流式发送控制台页面
fn send_dashboard_response<C: embedded_svc::http::server::Connection>(
    req: Request<C>,
) -> anyhow::Result<()> {
    let headers = [
        ("Content-Type", "text/html; charset=utf-8"),
        ("Connection", "close"),
    ];
    let mut resp = req
        .into_response(200, Some("OK"), &headers)
        .map_err(|e| anyhow!("Failed to initiate response: {:?}", e))?;

    // 1. 发送头部静态 HTML / CSS (存放在 Flash ROM, 0 内存占用)
    resp.write_all(DASHBOARD_HEAD.as_bytes())
        .map_err(|e| anyhow!("Failed to write dashboard head: {:?}", e))?;

    // 2. 流式遍历 SD 卡并逐行写入文件列表
    stream_file_list(&mut resp)?;

    // 3. 发送尾部容器闭合标签与 JavaScript 脚本 (存放在 Flash ROM, 0 内存占用)
    resp.write_all(DASHBOARD_TAIL.as_bytes())
        .map_err(|e| anyhow!("Failed to write dashboard tail: {:?}", e))?;

    Ok(())
}

const DASHBOARD_HEAD: &str = r#"<!DOCTYPE html>
<html>
<head>
  <meta charset='utf-8'>
  <meta name='viewport' content='width=device-width, initial-scale=1'>
  <title>Monad ESP32-S3 Control Center</title>
  <style>
    body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; background: #f4f6f8; margin: 0; padding: 20px; color: #333; }
    .container { max-width: 820px; margin: 0 auto; }
    header { background: white; padding: 18px 24px; border-radius: 12px; margin-bottom: 20px; box-shadow: 0 2px 10px rgba(0,0,0,0.04); display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 10px; }
    h1 { margin: 0; font-size: 19px; color: #2c3e50; display: flex; align-items: center; gap: 8px; }
    .header-right { display: flex; align-items: center; gap: 12px; }
    .user-badge { font-size: 12px; background: #e8f4fd; color: #2980b9; padding: 5px 12px; border-radius: 20px; font-weight: 600; }
    .lang-selector { display: flex; background: #eee; border-radius: 6px; padding: 2px; }
    .lang-opt { border: none; background: transparent; padding: 4px 10px; border-radius: 4px; font-size: 12px; cursor: pointer; color: #555; }
    .lang-opt.active { background: white; color: #2c3e50; font-weight: bold; box-shadow: 0 1px 3px rgba(0,0,0,0.1); }
    
    .panel { background: white; border-radius: 12px; padding: 20px; margin-bottom: 20px; box-shadow: 0 2px 10px rgba(0,0,0,0.04); }
    .panel-header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 15px; flex-wrap: wrap; gap: 10px; }
    .status-badge { font-size: 14px; padding: 6px 14px; border-radius: 20px; font-weight: 600; display: inline-flex; align-items: center; gap: 6px; }
    .status-idle { background: #f0f2f5; color: #666; }
    .status-rec { background: #fde8e8; color: #e02424; animation: pulse 1.5s infinite; }
    @keyframes pulse { 0% { opacity: 1; } 50% { opacity: 0.6; } 100% { opacity: 1; } }
    
    .controls { display: flex; gap: 12px; }
    .btn { padding: 10px 22px; border-radius: 8px; font-size: 14px; font-weight: bold; border: none; cursor: pointer; transition: all 0.2s; display: inline-flex; align-items: center; gap: 6px; }
    .btn-start { background: #27ae60; color: white; }
    .btn-start:hover { background: #219150; }
    .btn-stop { background: #e74c3c; color: white; }
    .btn-stop:hover { background: #c0392b; }
    .btn:disabled { opacity: 0.5; cursor: not-allowed; }

    .power-panel { background: #eef7ff; border: 1px solid #b9dcfb; border-radius: 12px; padding: 14px 20px; margin-bottom: 20px; display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 12px; }
    .power-info { display: flex; align-items: center; gap: 12px; }
    .power-icon { font-size: 24px; }
    .power-hint { font-size: 13px; color: #4b6584; margin-top: 3px; }
    .countdown { font-weight: bold; color: #e67e22; font-size: 16px; }
    .btn-power { background: #e67e22; color: white; }
    .btn-power:hover { background: #d35400; }
    
    .tip-box { background: #fff8e1; border-left: 4px solid #ffb300; padding: 12px 16px; font-size: 13px; color: #6d4c41; margin-bottom: 20px; border-radius: 4px; }
    
    .session-box { background: white; border-radius: 12px; padding: 18px; margin-bottom: 16px; box-shadow: 0 2px 10px rgba(0,0,0,0.04); }
    .session-box h3 { margin-top: 0; margin-bottom: 12px; font-size: 15px; color: #34495e; border-bottom: 1px solid #f0f0f0; padding-bottom: 8px; }
    .file-list { list-style: none; padding: 0; margin: 0; }
    .file-list li { display: flex; justify-content: space-between; align-items: center; padding: 10px 0; border-bottom: 1px solid #f8f9fa; font-size: 14px; }
    .file-list li:last-child { border-bottom: none; }
    .fname { font-family: monospace; font-size: 14px; color: #2c3e50; }
    .fsize { color: #888; font-size: 13px; margin: 0 15px; }
    .file-actions { display: flex; gap: 8px; }
    .dl-btn { background: #2980b9; color: white; text-decoration: none; padding: 6px 14px; border-radius: 6px; font-size: 13px; font-weight: 600; }
    .dl-btn:hover { background: #1f618d; }
    .del-btn { background: #e74c3c; color: white; border: none; padding: 6px 14px; border-radius: 6px; font-size: 13px; font-weight: 600; cursor: pointer; }
    .del-btn:hover { background: #c0392b; }
    .del-btn:disabled { opacity: 0.5; cursor: not-allowed; }
    .empty { color: #999; font-style: italic; padding: 10px 0; }
    .empty-card { background: white; padding: 40px; text-align: center; color: #888; border-radius: 12px; }
  </style>
</head>
<body>
  <div class='container'>
    <header>
      <h1 id='txt-title'>🗄️ Monad ESP32-S3 黑匣子控制中心</h1>
      <div class='header-right'>
        <span class='user-badge'>👤 <span id='txt-user'>user (已验证)</span></span>
        <div class='lang-selector'>
          <button class='lang-opt' onclick="setLang('zh')" id='opt-zh'>中</button>
          <button class='lang-opt' onclick="setLang('en')" id='opt-en'>EN</button>
          <button class='lang-opt' onclick="setLang('ja')" id='opt-ja'>日</button>
        </div>
      </div>
    </header>

    <div class='power-panel'>
      <div class='power-info'>
        <span class='power-icon'>🔋</span>
        <div>
          <strong id='txt-wifi-title'>户外低功耗节能模式</strong>
          <div class='power-hint' id='txt-wifi-hint'>
            WiFi 射频将在无操作 <span id='wifi-countdown' class='countdown'>60</span> 秒后自动切断以节省电量。双击 <strong>GPIO42</strong> 按键可重新唤醒。
          </div>
        </div>
      </div>
      <button class='btn btn-power' onclick='turnOffWifi()' id='btn-wifi-off'>
        ⚡ <span id='txt-btn-wifi-off'>立即关闭 WiFi 省电</span>
      </button>
    </div>

    <div class='panel'>
      <div class='panel-header'>
        <div id='status-badge' class='status-badge status-idle'>
          <span id='status-text'>⚪ 待机中 (未录制)</span>
        </div>
        <div class='controls'>
          <button id='btn-start' class='btn btn-start' onclick='startRec()'>▶️ <span id='txt-btn-start'>开始录制</span></button>
          <button id='btn-stop' class='btn btn-stop' onclick='stopRec()' disabled>⏹️ <span id='txt-btn-stop'>停止录制 (写Footer)</span></button>
        </div>
      </div>
      <div style='font-size:13px;color:#777;' id='session-info'></div>
    </div>

    <div class='tip-box' id='txt-tip'>
      💡 <strong>PlotJuggler 提示</strong>：下载 <code>session_xxxx.mcap</code> 文件后，直接拖入 PlotJuggler 即可绘制完整连续波形！
    </div>

    <div id='files-container'>
"#;

const DASHBOARD_TAIL: &str = r#"    </div>
  </div>

  <script>
    const i18n = {
      zh: {
        title: "🗄️ Monad ESP32-S3 黑匣子控制中心",
        user: "user (已验证)",
        idle: "⚪ 待机中 (未录制)",
        recording: "🔴 正在录制中...",
        btn_start: "开始录制",
        btn_stop: "停止录制 (写Footer)",
        wifi_title: "户外低功耗节能模式",
        wifi_hint: "WiFi 射频将在无操作 <span id='wifi-countdown' class='countdown'>--</span> 秒后自动切断以节省电量。双击 <strong>GPIO42</strong> 按键可重新唤醒。",
        btn_wifi_off: "立即关闭 WiFi 省电",
        confirm_wifi_off: "确定要立即切断 WiFi AP 射频进入省电模式吗？\n\n录制不受影响。下次需要查看或导出数据时，请双击 GPIO42 按键重新开启 WiFi。",
        wifi_off_alert: "WiFi AP 正在切断射频进入极低功耗模式。\n\n下次需要使用时，请双击 GPIO42 按键重新唤醒 WiFi！",
        tip: "💡 <strong>PlotJuggler 提示</strong>：下载 <code>session_xxxx.mcap</code> 文件后，直接拖入 PlotJuggler 即可绘制完整连续波形！",
        session_prefix: "录制文件",
        dl: "⬇️ 下载",
        del: "🗑️ 删除",
        confirm_delete: "确定要删除这个录制文件吗？此操作不可恢复！",
        delete_ok: "文件已删除",
        delete_fail: "删除失败",
        delete_active: "正在录制的文件不能删除，请先停止录制。",
        no_files: "当前 SD 卡暂无录制文件。",
        empty_folder: "(空目录)",
        confirm_stop: "确定要停止当前录制？"
      },
      en: {
        title: "🗄️ Monad ESP32-S3 Control Center",
        user: "user (Authenticated)",
        idle: "⚪ Standby (Idle)",
        recording: "🔴 Recording...",
        btn_start: "Start Recording",
        btn_stop: "Stop & Finalize",
        wifi_title: "Outdoor Low-Power Mode",
        wifi_hint: "WiFi RF auto-shuts down after <span id='wifi-countdown' class='countdown'>--</span>s of inactivity to save battery. Double-click the <strong>GPIO42</strong> button to wake.",
        btn_wifi_off: "Turn Off WiFi (Save Power)",
        confirm_wifi_off: "Turn off WiFi AP now?\n\nRecording will continue uninterrupted. Double-click the GPIO42 button anytime to re-enable WiFi.",
        wifi_off_alert: "WiFi AP is shutting down for ultra-low-power mode.\n\nDouble-click the GPIO42 button anytime to reconnect!",
        tip: "💡 <strong>PlotJuggler Tip</strong>: Download the <code>session_xxxx.mcap</code> file and open it directly in PlotJuggler to see the full waveform!",
        session_prefix: "Session File",
        dl: "⬇️ Download",
        del: "🗑️ Delete",
        confirm_delete: "Delete this recording? This cannot be undone!",
        delete_ok: "File deleted",
        delete_fail: "Failed to delete file",
        delete_active: "Cannot delete the file being recorded. Stop recording first.",
        no_files: "No recorded files found on SD card.",
        empty_folder: "(Empty folder)",
        confirm_stop: "Stop current recording?"
      },
      ja: {
        title: "🗄️ Monad ESP32-S3 コントロールセンター",
        user: "user (認証済み)",
        idle: "⚪ 待機中 (未記録)",
        recording: "🔴 記録中...",
        btn_start: "録画開始",
        btn_stop: "録画停止 (フッター保存)",
        wifi_title: "屋外低消費電力モード",
        wifi_hint: "省電力のため、Web操作なし<span id='wifi-countdown' class='countdown'>--</span>秒後にWiFi RFが自動停止します。<strong>GPIO42</strong>ボタンをダブルクリックで再起動できます。",
        btn_wifi_off: "今すぐWiFiをOFF (節電)",
        confirm_wifi_off: "今すぐWiFi APを停止しますか？\n\n記録は継続されます。再接続時はGPIO42ボタンをダブルクリックしてください。",
        wifi_off_alert: "WiFi APを停止し省電力モードに入ります。\n\n次回接続時はGPIO42ボタンをダブルクリックしてください！",
        tip: "💡 <strong>PlotJugglerのヒント</strong>：<code>session_xxxx.mcap</code> をダウンロードし、PlotJuggler に直接読み込めば完全な波形が表示されます！",
        session_prefix: "セッションファイル",
        dl: "⬇️ ダウンロード",
        del: "🗑️ 削除",
        confirm_delete: "この録画ファイルを削除しますか？この操作は取り消せません！",
        delete_ok: "ファイルを削除しました",
        delete_fail: "削除に失敗しました",
        delete_active: "録画中のファイルは削除できません。先に録画を停止してください。",
        no_files: "SDカードに録画ファイルがありません。",
        empty_folder: "(空のフォルダ)",
        confirm_stop: "記録を停止？"
      }
    };

    let currentLang = localStorage.getItem('monad_lang') || 'zh';

    function setLang(lang) {
      currentLang = lang;
      localStorage.setItem('monad_lang', lang);
      document.querySelectorAll('.lang-opt').forEach(b => b.classList.remove('active'));
      const activeBtn = document.getElementById('opt-' + lang);
      if (activeBtn) activeBtn.classList.add('active');

      const t = i18n[lang];
      document.getElementById('txt-title').innerHTML = t.title;
      document.getElementById('txt-user').innerText = t.user;
      document.getElementById('txt-wifi-title').innerText = t.wifi_title;
      document.getElementById('txt-wifi-hint').innerHTML = t.wifi_hint;
      document.getElementById('txt-btn-wifi-off').innerText = t.btn_wifi_off;
      document.getElementById('txt-btn-start').innerText = t.btn_start;
      document.getElementById('txt-btn-stop').innerText = t.btn_stop;
      document.getElementById('txt-tip').innerHTML = t.tip;
      document.querySelectorAll('.i18n-session').forEach(e => e.innerText = t.session_prefix);
      document.querySelectorAll('.i18n-dl').forEach(e => e.innerText = t.dl);
      document.querySelectorAll('.i18n-del').forEach(e => e.innerText = t.del);
      document.querySelectorAll('.i18n-no-files').forEach(e => e.innerText = t.no_files);
      document.querySelectorAll('.i18n-empty-folder').forEach(e => e.innerText = t.empty_folder);
      updateStatusBadge();
    }

    let isRecordingGlobal = false;
    let sessionNameGlobal = "";
    let frameCountGlobal = 0;

    function updateStatusBadge() {
      const t = i18n[currentLang];
      const badge = document.getElementById('status-badge');
      const stext = document.getElementById('status-text');
      const info = document.getElementById('session-info');
      const btnStart = document.getElementById('btn-start');
      const btnStop = document.getElementById('btn-stop');

      if (isRecordingGlobal) {
        badge.className = 'status-badge status-rec';
        stext.innerText = t.recording;
        info.innerText = `Session: ${sessionNameGlobal} | Frames: ${frameCountGlobal}`;
        btnStart.disabled = true;
        btnStop.disabled = false;
      } else {
        badge.className = 'status-badge status-idle';
        stext.innerText = t.idle;
        info.innerText = '';
        btnStart.disabled = false;
        btnStop.disabled = true;
      }
    }

    async function pollStatus() {
      try {
        const res = await fetch('/api/status');
        if (res.ok) {
          const data = await res.json();
          isRecordingGlobal = data.recording;
          sessionNameGlobal = data.session;
          frameCountGlobal = data.frames;
          if (data.mode === 'sta') {
            const titleEl = document.getElementById('txt-wifi-title');
            const hintEl = document.getElementById('txt-wifi-hint');
            const offBtn = document.getElementById('btn-wifi-off');
            if (offBtn) offBtn.style.display = 'none';
            if (titleEl) titleEl.innerText = "局域网在线模式 (STA Mode)";
            if (hintEl) {
              const mdnsLink = data.mdns ? `<a href='http://${data.mdns}' target='_blank' style='color:#2980b9;font-weight:bold;text-decoration:underline;'>http://${data.mdns}</a>` : 'http://monad.local';
              if (data.sta_connected) {
                hintEl.innerHTML = `已连入路由器: <strong>${data.sta_ssid}</strong> | 域名直达: <strong>${mdnsLink}</strong> (IP: ${data.sta_ip || '--'})`;
              } else {
                hintEl.innerHTML = `正在连接目标路由器: <strong>${data.sta_ssid}</strong>... (局域网域名: <strong>${mdnsLink}</strong>)`;
              }
            }
          } else {
            const offBtn = document.getElementById('btn-wifi-off');
            if (offBtn) offBtn.style.display = '';
            if (data.wifi_remaining_s !== undefined) {
              const cd = document.getElementById('wifi-countdown');
              if (cd) cd.innerText = data.wifi_remaining_s;
            }
          }
          updateStatusBadge();
          document.querySelectorAll('.del-btn').forEach(b => {
            b.disabled = isRecordingGlobal && b.dataset.file === sessionNameGlobal;
          });
        }
      } catch (e) {}
    }

    async function deleteFile(event, fileName) {
      const t = i18n[currentLang];
      if (!confirm(`${t.confirm_delete}\n\n${fileName}`)) return;
      try {
        const res = await fetch('/api/delete?file=' + encodeURIComponent(fileName), { method: 'POST' });
        const data = await res.json().catch(() => ({}));
        if (res.ok) {
          alert(`${t.delete_ok}: ${fileName}`);
          location.reload();
          return;
        }
        alert(data.message === 'cannot delete active recording' ? t.delete_active : (data.message || t.delete_fail));
      } catch (e) {
        alert(t.delete_fail + ': ' + e);
      }
    }

    async function turnOffWifi() {
      const t = i18n[currentLang];
      if (!confirm(t.confirm_wifi_off)) return;
      try {
        await fetch('/api/wifi/off', { method: 'POST' });
        alert(t.wifi_off_alert);
      } catch (e) {
        alert(t.wifi_off_alert);
      }
    }

    async function startRec() {
      const btn = document.getElementById('btn-start');
      btn.disabled = true;
      try {
        const res = await fetch('/api/record/start', { method: 'POST' });
        if (res.ok) {
          await pollStatus();
        }
      } catch (e) {
        alert('启动录制失败: ' + e);
      }
    }

    async function stopRec() {
      const t = i18n[currentLang];
      if (!confirm(t.confirm_stop)) return;
      const btn = document.getElementById('btn-stop');
      btn.disabled = true;
      try {
        const res = await fetch('/api/record/stop', { method: 'POST' });
        if (res.ok) {
          await pollStatus();
          setTimeout(() => location.reload(), 800);
        }
      } catch (e) {
        alert('停止录制失败: ' + e);
      }
    }

    setLang(currentLang);
    pollStatus();
    setInterval(pollStatus, 1000);
  </script>
</body>
</html>
"#;

fn format_size(bytes: u64) -> String {
    if bytes < 1024 {
        format!("{} B", bytes)
    } else if bytes < 1024 * 1024 {
        format!("{:.1} KB", bytes as f64 / 1024.0)
    } else {
        format!("{:.2} MB", bytes as f64 / (1024.0 * 1024.0))
    }
}
