#![allow(dead_code)]

use anyhow::Result;
use esp_idf_svc::mdns::EspMdns;
use log::{info, warn};

/// mDNS 广播与服务发现生命周期管理器
pub struct MdnsManager {
    mdns: Option<EspMdns>,
}

impl MdnsManager {
    pub fn new() -> Self {
        Self { mdns: None }
    }

    /// 启动 mDNS 广播服务 (绑定 HTTP 端口，解析为 <hostname>.local)
    pub fn start(&mut self, hostname: &str, instance_name: &str, port: u16) -> Result<()> {
        if self.mdns.is_some() {
            return Ok(());
        }

        let domain = format!("{}.local", hostname);
        info!("Initializing mDNS responder (http://{})...", domain);
        let mut mdns = match EspMdns::take() {
            Ok(m) => m,
            Err(e) => {
                warn!("Failed to initialize mDNS hardware instance: {:#}", e);
                return Err(anyhow::anyhow!("EspMdns::take failed: {:#}", e));
            }
        };

        if let Err(e) = mdns.set_hostname(hostname) {
            warn!("Failed to set mDNS hostname '{}': {:#}", hostname, e);
        }

        if let Err(e) = mdns.set_instance_name(instance_name) {
            warn!("Failed to set mDNS instance name: {:#}", e);
        }

        // 向局域网广播 HTTP 服务 (_http._tcp)
        if let Err(e) = mdns.add_service(
            Some(instance_name),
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
        info!("🏷️ [mDNS] Local Domain Active: http://{}", domain);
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
