#![allow(dead_code)]

use anyhow::Result;
use esp_idf_svc::mdns::EspMdns;
use log::{info, warn};

/// mDNS 主机名前缀（最终局域网访问地址为 http://<MDNS_HOSTNAME>.local）
pub const MDNS_HOSTNAME: &str = "monad";
pub const MDNS_INSTANCE: &str = "Monad ESP32-S3 Telemetry";
pub const MDNS_DOMAIN: &str = "monad.local";

/// mDNS 广播与服务发现生命周期管理器
pub struct MdnsManager {
    mdns: Option<EspMdns>,
}

impl MdnsManager {
    pub fn new() -> Self {
        Self { mdns: None }
    }

    /// 启动 mDNS 广播服务 (绑定 HTTP 80 端口，解析为 monad.local)
    pub fn start(&mut self, port: u16) -> Result<()> {
        if self.mdns.is_some() {
            return Ok(());
        }

        info!("Initializing mDNS responder (http://{})...", MDNS_DOMAIN);
        let mut mdns = match EspMdns::take() {
            Ok(m) => m,
            Err(e) => {
                warn!("Failed to initialize mDNS hardware instance: {:#}", e);
                return Err(anyhow::anyhow!("EspMdns::take failed: {:#}", e));
            }
        };

        if let Err(e) = mdns.set_hostname(MDNS_HOSTNAME) {
            warn!("Failed to set mDNS hostname '{}': {:#}", MDNS_HOSTNAME, e);
        }

        if let Err(e) = mdns.set_instance_name(MDNS_INSTANCE) {
            warn!("Failed to set mDNS instance name: {:#}", e);
        }

        // 向局域网广播 HTTP 服务 (_http._tcp)
        if let Err(e) = mdns.add_service(
            Some(MDNS_INSTANCE),
            "_http",
            "_tcp",
            port,
            &[
                ("path", "/"),
                ("device", "esp32s3"),
                ("app", "monad-telemetry"),
            ],
        ) {
            warn!("Failed to advertise HTTP service on mDNS: {:#}", e);
        }

        info!("==================================================");
        info!("🏷️ [mDNS] Local Domain Active: http://{}", MDNS_DOMAIN);
        info!("==================================================");

        self.mdns = Some(mdns);
        Ok(())
    }

    /// 停止并销毁 mDNS 服务
    pub fn stop(&mut self) {
        if let Some(mdns) = self.mdns.take() {
            drop(mdns);
            info!("mDNS responder stopped.");
        }
    }

    /// 当前 mDNS 是否处于活跃状态
    pub fn is_active(&self) -> bool {
        self.mdns.is_some()
    }
}

impl Default for MdnsManager {
    fn default() -> Self {
        Self::new()
    }
}
