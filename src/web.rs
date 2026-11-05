#![allow(dead_code)]

use std::fs::File;
use std::io::Read as IoRead;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::{anyhow, Context, Result};
use embedded_svc::http::server::Request;
use embedded_svc::http::Method;
use embedded_svc::io::Write as EmbedWrite;
use embedded_svc::wifi::{AccessPointConfiguration, AuthMethod, Configuration};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::modem::Modem;
use esp_idf_svc::http::server::{Configuration as HttpServerConfig, EspHttpServer};
use esp_idf_svc::nvs::{EspDefaultNvs, EspDefaultNvsPartition};
use esp_idf_svc::wifi::{BlockingWifi, EspWifi};
use log::{info, warn};

pub const DEFAULT_USERNAME: &str = "user";
pub const AP_SSID: &str = "Monad-ESP32S3";

/// 录制控制与状态同步
#[derive(Debug, Clone)]
pub struct RecordControl {
    /// 目标状态请求：None 无动作，Some(true) 请求开启，Some(false) 请求停止
    pub request: Option<bool>,
    /// 当前是否正在录制
    pub is_recording: bool,
    /// 当前会话目录 (如 "session_0001")
    pub current_session: String,
    /// 当前切片序号
    pub current_part: u32,
    /// 本次会话已录制帧数
    pub frames_recorded: u64,
}

impl Default for RecordControl {
    fn default() -> Self {
        Self {
            request: None,
            is_recording: false,
            current_session: String::new(),
            current_part: 0,
            frames_recorded: 0,
        }
    }
}

/// NVS 凭据持久化存储
pub struct AuthStore {
    nvs: EspDefaultNvs,
    cached_password: Option<String>,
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

        Ok(Self {
            nvs,
            cached_password,
        })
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

/// 初始化 WiFi SoftAP (若未注册则开放无密码，若已注册则启用 WPA2 密码)
pub fn init_wifi_ap(
    modem: Modem<'static>,
    sys_loop: EspSystemEventLoop,
    nvs_partition: EspDefaultNvsPartition,
    initial_password: Option<&str>,
) -> Result<BlockingWifi<EspWifi<'static>>> {
    info!("Initializing WiFi SoftAP (SSID: '{}')...", AP_SSID);

    let mut wifi = BlockingWifi::wrap(
        EspWifi::new(modem, sys_loop.clone(), Some(nvs_partition))?,
        sys_loop,
    )?;

    configure_ap(&mut wifi, initial_password)?;

    wifi.start()?;
    wifi.wait_netif_up()?;

    if let Some(pwd) = initial_password {
        info!("WiFi AP active with WPA2 password '{}'", pwd);
    } else {
        info!("WiFi AP active with OPEN mode (no password, registration required on web)");
    }
    info!("Connect to WiFi '{}' and open http://192.168.71.1 (or http://192.168.4.1)", AP_SSID);

    Ok(wifi)
}

fn configure_ap(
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

/// 启动嵌入式 HTTP Web 服务器
pub fn start_web_server(
    auth_store: Arc<Mutex<AuthStore>>,
    wifi_shared: Arc<Mutex<Option<BlockingWifi<EspWifi<'static>>>>>,
    record_ctrl: Arc<Mutex<RecordControl>>,
) -> Result<EspHttpServer<'static>> {
    let server_config = HttpServerConfig {
        stack_size: 12288,
        max_uri_handlers: 12,
        ..Default::default()
    };

    let mut server = EspHttpServer::new(&server_config)
        .context("Failed to start EspHttpServer")?;

    // ==========================================
    // 路由 1: GET / (根路径: 注册页面 或 文件管理控制台)
    // ==========================================
    let auth_for_root = auth_store.clone();
    server.fn_handler("/", Method::Get, move |req| {
        let auth = auth_for_root.lock().unwrap();

        if !auth.is_registered() {
            let html = render_register_page(None);
            return send_html_response(req, 200, "OK", &html);
        }

        let auth_hdr = req.header("Authorization");
        if !auth.verify_auth(auth_hdr) {
            return send_unauthorized_response(req);
        }

        let html = render_dashboard_page();
        send_html_response(req, 200, "OK", &html)
    })?;

    // ==========================================
    // 路由 2: POST /setup (初次密码设置与激活)
    // ==========================================
    let auth_for_setup = auth_store.clone();
    let wifi_for_setup = wifi_shared.clone();
    server.fn_handler::<anyhow::Error, _>("/setup", Method::Post, move |mut req| {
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

        // 先发送成功页面给浏览器，确保用户能看到新密码提示
        let html = render_setup_success_page(&pwd);
        let _ = send_html_response(req, 200, "OK", &html);

        // 然后异步切换 WiFi 热点模式为 WPA2 加密
        let pwd_clone = pwd.clone();
        let wifi_bg = wifi_for_setup.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(1500));
            if let Ok(mut wifi_guard) = wifi_bg.lock() {
                if let Some(ref mut wifi) = *wifi_guard {
                    if let Err(e) = configure_ap(wifi, Some(&pwd_clone)) {
                        warn!("Failed to reconfigure WiFi AP: {:#}", e);
                    } else {
                        info!("WiFi AP reconfigured with WPA2 password. Old connections reset.");
                    }
                }
            }
        });

        Ok(())
    })?;

    // ==========================================
    // 路由 3: POST /api/record/start (开始录制)
    // ==========================================
    let auth_for_start = auth_store.clone();
    let ctrl_for_start = record_ctrl.clone();
    server.fn_handler::<anyhow::Error, _>("/api/record/start", Method::Post, move |req| {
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
    server.fn_handler::<anyhow::Error, _>("/api/record/stop", Method::Post, move |req| {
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
    // 路由 5: GET /api/status (查询当前录制状态与帧数)
    // ==========================================
    let auth_for_status = auth_store.clone();
    let ctrl_for_status = record_ctrl.clone();
    server.fn_handler::<anyhow::Error, _>("/api/status", Method::Get, move |req| {
        let auth = auth_for_status.lock().unwrap();
        if !auth.is_registered() || !auth.verify_auth(req.header("Authorization")) {
            return send_unauthorized_response(req);
        }

        let ctrl = ctrl_for_status.lock().unwrap();
        let json = format!(
            r#"{{"recording":{},"session":"{}","part":{},"frames":{}}}"#,
            ctrl.is_recording, ctrl.current_session, ctrl.current_part, ctrl.frames_recorded
        );

        send_json_response(req, 200, &json)
    })?;

    // ==========================================
    // 路由 6: GET /download (文件安全分块流式下载)
    // ==========================================
    let auth_for_dl = auth_store.clone();
    server.fn_handler::<anyhow::Error, _>("/download", Method::Get, move |req| {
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

        if decoded_rel.contains("..") || decoded_rel.starts_with('/') {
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

/// 渲染支持中/英/日多语言切换与开始/停止录制控制的综合管理控制台
fn render_dashboard_page() -> String {
    let mut file_list_html = String::new();

    if let Ok(entries) = std::fs::read_dir("/sdcard") {
        let mut dirs: Vec<_> = entries.flatten().collect();
        dirs.sort_by_key(|e| e.file_name());

        for dir_entry in dirs {
            if let Ok(ft) = dir_entry.file_type() {
                let name = dir_entry.file_name().into_string().unwrap_or_default();
                if ft.is_dir() && name.starts_with("session_") {
                    file_list_html.push_str(&format!(
                        "<div class='session-box'><h3>📁 <span class='i18n-session'>会话目录</span>: {}</h3><ul class='file-list'>",
                        name
                    ));

                    let dir_path = format!("/sdcard/{}", name);
                    if let Ok(sub_entries) = std::fs::read_dir(&dir_path) {
                        let mut files: Vec<_> = sub_entries.flatten().collect();
                        files.sort_by_key(|e| e.file_name());

                        if files.is_empty() {
                            file_list_html.push_str("<li class='empty i18n-empty-folder'>(空目录)</li>");
                        }

                        for file in files {
                            let fname = file.file_name().into_string().unwrap_or_default();
                            let flen = file.metadata().map(|m| m.len()).unwrap_or(0);
                            let size_str = format_size(flen);
                            let download_path = format!("{}/{}", name, fname);

                            file_list_html.push_str(&format!(
                                r#"<li>
                                    <span class='fname'>📄 {}</span>
                                    <span class='fsize'>{}</span>
                                    <a class='dl-btn' href='/download?file={}'><span class='i18n-dl'>⬇️ 下载</span></a>
                                  </li>"#,
                                fname, size_str, download_path
                            ));
                        }
                    }

                    file_list_html.push_str("</ul></div>");
                }
            }
        }
    }

    if file_list_html.is_empty() {
        file_list_html = "<div class='empty-card i18n-no-files'>当前 SD 卡暂无录制文件。</div>".to_string();
    }

    format!(
        r#"<!DOCTYPE html>
<html>
<head>
  <meta charset='utf-8'>
  <meta name='viewport' content='width=device-width, initial-scale=1'>
  <title>Monad ESP32-S3 Control Center</title>
  <style>
    body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; background: #f4f6f8; margin: 0; padding: 20px; color: #333; }}
    .container {{ max-width: 820px; margin: 0 auto; }}
    header {{ background: white; padding: 18px 24px; border-radius: 12px; margin-bottom: 20px; box-shadow: 0 2px 10px rgba(0,0,0,0.04); display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 10px; }}
    h1 {{ margin: 0; font-size: 19px; color: #2c3e50; display: flex; align-items: center; gap: 8px; }}
    .header-right {{ display: flex; align-items: center; gap: 12px; }}
    .user-badge {{ font-size: 12px; background: #e8f4fd; color: #2980b9; padding: 5px 12px; border-radius: 20px; font-weight: 600; }}
    .lang-selector {{ display: flex; background: #eee; border-radius: 6px; padding: 2px; }}
    .lang-opt {{ border: none; background: transparent; padding: 4px 10px; border-radius: 4px; font-size: 12px; cursor: pointer; color: #555; }}
    .lang-opt.active {{ background: white; color: #2c3e50; font-weight: bold; box-shadow: 0 1px 3px rgba(0,0,0,0.1); }}
    
    .panel {{ background: white; border-radius: 12px; padding: 20px; margin-bottom: 20px; box-shadow: 0 2px 10px rgba(0,0,0,0.04); }}
    .panel-header {{ display: flex; justify-content: space-between; align-items: center; margin-bottom: 15px; flex-wrap: wrap; gap: 10px; }}
    .status-badge {{ font-size: 14px; padding: 6px 14px; border-radius: 20px; font-weight: 600; display: inline-flex; align-items: center; gap: 6px; }}
    .status-idle {{ background: #f0f2f5; color: #666; }}
    .status-rec {{ background: #fde8e8; color: #e02424; animation: pulse 1.5s infinite; }}
    @keyframes pulse {{ 0% {{ opacity: 1; }} 50% {{ opacity: 0.6; }} 100% {{ opacity: 1; }} }}
    
    .controls {{ display: flex; gap: 12px; }}
    .btn {{ padding: 10px 22px; border-radius: 8px; font-size: 14px; font-weight: bold; border: none; cursor: pointer; transition: all 0.2s; display: inline-flex; align-items: center; gap: 6px; }}
    .btn-start {{ background: #27ae60; color: white; }}
    .btn-start:hover {{ background: #219150; }}
    .btn-stop {{ background: #e74c3c; color: white; }}
    .btn-stop:hover {{ background: #c0392b; }}
    .btn:disabled {{ opacity: 0.5; cursor: not-allowed; }}
    
    .tip-box {{ background: #fff8e1; border-left: 4px solid #ffb300; padding: 12px 16px; font-size: 13px; color: #6d4c41; margin-bottom: 20px; border-radius: 4px; }}
    
    .session-box {{ background: white; border-radius: 12px; padding: 18px; margin-bottom: 16px; box-shadow: 0 2px 10px rgba(0,0,0,0.04); }}
    .session-box h3 {{ margin-top: 0; margin-bottom: 12px; font-size: 15px; color: #34495e; border-bottom: 1px solid #f0f0f0; padding-bottom: 8px; }}
    .file-list {{ list-style: none; padding: 0; margin: 0; }}
    .file-list li {{ display: flex; justify-content: space-between; align-items: center; padding: 10px 0; border-bottom: 1px solid #f8f9fa; font-size: 14px; }}
    .file-list li:last-child {{ border-bottom: none; }}
    .fname {{ font-family: monospace; font-size: 14px; color: #2c3e50; }}
    .fsize {{ color: #888; font-size: 13px; margin: 0 15px; }}
    .dl-btn {{ background: #2980b9; color: white; text-decoration: none; padding: 6px 14px; border-radius: 6px; font-size: 13px; font-weight: 600; }}
    .dl-btn:hover {{ background: #1f618d; }}
    .empty {{ color: #999; font-style: italic; padding: 10px 0; }}
    .empty-card {{ background: white; padding: 40px; text-align: center; color: #888; border-radius: 12px; }}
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
      💡 <strong>PlotJuggler 提示</strong>：下载同一会话目录下的所有 <code>part_*.mcap</code>，并在 PlotJuggler 中全选载入，即可自动合并为一条完整连续波形！
    </div>

    <div id='files-container'>
      {}
    </div>
  </div>

  <script>
    const i18n = {{
      zh: {{
        title: "🗄️ Monad ESP32-S3 黑匣子控制中心",
        user: "user (已验证)",
        idle: "⚪ 待机中 (未录制)",
        recording: "🔴 正在录制中...",
        btn_start: "开始录制",
        btn_stop: "停止录制 (写Footer)",
        tip: "💡 <strong>PlotJuggler 提示</strong>：下载同一会话目录下的所有 <code>part_*.mcap</code>，并在 PlotJuggler 中全选载入，即可自动合并为一条完整连续波形！",
        session_prefix: "会话目录",
        dl: "⬇️ 下载",
        no_files: "当前 SD 卡暂无录制文件。",
        empty_folder: "(空目录)",
        confirm_stop: "确定要停止当前录制并安全封口写入 Footer 吗？"
      }},
      en: {{
        title: "🗄️ Monad ESP32-S3 Control Center",
        user: "user (Authenticated)",
        idle: "⚪ Standby (Idle)",
        recording: "🔴 Recording...",
        btn_start: "Start Recording",
        btn_stop: "Stop & Finalize",
        tip: "💡 <strong>PlotJuggler Tip</strong>: Select all <code>part_*.mcap</code> files in the session folder to merge into one continuous waveform!",
        session_prefix: "Session Folder",
        dl: "⬇️ Download",
        no_files: "No recorded files found on SD card.",
        empty_folder: "(Empty folder)",
        confirm_stop: "Stop current recording and finalize MCAP footer?"
      }},
      ja: {{
        title: "🗄️ Monad ESP32-S3 コントロールセンター",
        user: "user (認証済み)",
        idle: "⚪ 待機中 (未記録)",
        recording: "🔴 記録中...",
        btn_start: "録画開始",
        btn_stop: "録画停止 (フッター保存)",
        tip: "💡 <strong>PlotJugglerのヒント</strong>：セッション内の全 <code>part_*.mcap</code> を同時に読み込むと、1本の連続した波形として自動結合されます！",
        session_prefix: "セッションフォルダ",
        dl: "⬇️ ダウンロード",
        no_files: "SDカードに録画ファイルがありません。",
        empty_folder: "(空のフォルダ)",
        confirm_stop: "記録を停止し、MCAPフッターを保存しますか？"
      }}
    }};

    let currentLang = localStorage.getItem('monad_lang') || 'zh';

    function setLang(lang) {{
      currentLang = lang;
      localStorage.setItem('monad_lang', lang);
      document.querySelectorAll('.lang-opt').forEach(b => b.classList.remove('active'));
      const activeBtn = document.getElementById('opt-' + lang);
      if (activeBtn) activeBtn.classList.add('active');

      const t = i18n[lang];
      document.getElementById('txt-title').innerHTML = t.title;
      document.getElementById('txt-user').innerText = t.user;
      document.getElementById('txt-btn-start').innerText = t.btn_start;
      document.getElementById('txt-btn-stop').innerText = t.btn_stop;
      document.getElementById('txt-tip').innerHTML = t.tip;
      document.querySelectorAll('.i18n-session').forEach(e => e.innerText = t.session_prefix);
      document.querySelectorAll('.i18n-dl').forEach(e => e.innerText = t.dl);
      document.querySelectorAll('.i18n-no-files').forEach(e => e.innerText = t.no_files);
      document.querySelectorAll('.i18n-empty-folder').forEach(e => e.innerText = t.empty_folder);
      updateStatusBadge();
    }}

    let isRecordingGlobal = false;
    let sessionNameGlobal = "";
    let frameCountGlobal = 0;

    function updateStatusBadge() {{
      const t = i18n[currentLang];
      const badge = document.getElementById('status-badge');
      const stext = document.getElementById('status-text');
      const info = document.getElementById('session-info');
      const btnStart = document.getElementById('btn-start');
      const btnStop = document.getElementById('btn-stop');

      if (isRecordingGlobal) {{
        badge.className = 'status-badge status-rec';
        stext.innerText = t.recording;
        info.innerText = `Session: ${{sessionNameGlobal}} | Frames: ${{frameCountGlobal}}`;
        btnStart.disabled = true;
        btnStop.disabled = false;
      }} else {{
        badge.className = 'status-badge status-idle';
        stext.innerText = t.idle;
        info.innerText = '';
        btnStart.disabled = false;
        btnStop.disabled = true;
      }}
    }}

    async function pollStatus() {{
      try {{
        const res = await fetch('/api/status');
        if (res.ok) {{
          const data = await res.json();
          isRecordingGlobal = data.recording;
          sessionNameGlobal = data.session;
          frameCountGlobal = data.frames;
          updateStatusBadge();
        }}
      }} catch (e) {{}}
    }}

    async function startRec() {{
      const btn = document.getElementById('btn-start');
      btn.disabled = true;
      try {{
        const res = await fetch('/api/record/start', {{ method: 'POST' }});
        if (res.ok) {{
          await pollStatus();
        }}
      }} catch (e) {{
        alert('启动录制失败: ' + e);
      }}
    }}

    async function stopRec() {{
      const t = i18n[currentLang];
      if (!confirm(t.confirm_stop)) return;
      const btn = document.getElementById('btn-stop');
      btn.disabled = true;
      try {{
        const res = await fetch('/api/record/stop', {{ method: 'POST' }});
        if (res.ok) {{
          await pollStatus();
          setTimeout(() => location.reload(), 800);
        }}
      }} catch (e) {{
        alert('停止录制失败: ' + e);
      }}
    }}

    setLang(currentLang);
    pollStatus();
    setInterval(pollStatus, 1000);
  </script>
</body>
</html>"#,
        file_list_html
    )
}

fn format_size(bytes: u64) -> String {
    if bytes < 1024 {
        format!("{} B", bytes)
    } else if bytes < 1024 * 1024 {
        format!("{:.1} KB", bytes as f64 / 1024.0)
    } else {
        format!("{:.2} MB", bytes as f64 / (1024.0 * 1024.0))
    }
}
