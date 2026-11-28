# AGENTS.md

本文件为在本仓库工作的 AI agent 提供项目约定与编码规则。

## 项目概览

- **项目**：`monad-esp32s3`，基于 ESP32-S3 的 IMU + 线性位移传感器数据采集/记录设备。
- **技术栈**：Rust 2021、`esp-idf-svc` 0.53、ESP-IDF v5.5.3、目标平台 `xtensa-esp32s3-espidf`。
- **核心功能**：MPU6050 IMU + ADS1115 双路线性位移采样，Protobuf 编码后以 MCAP 写入 SD 卡；支持 BLE 配网/唤醒、WiFi STA HTTP REST API、mDNS、按键/LED 控制。
- **主要模块**：
  - `src/main.rs`：系统启动、任务编排、采样/落盘主流程。
  - `src/mpu6050.rs`：MPU6050 驱动、姿态解算。
  - `src/ads1115.rs`：ADS1115 ADC 与位移换算。
  - `src/mcap.rs`：MCAP 流式写入。
  - `src/sdcard.rs`：SD 卡挂载。
  - `src/web.rs`：WiFi/HTTP API/认证/状态管理。
  - `src/ble_config.rs`：BLE GATT 配网与唤醒。
  - `src/button.rs`：按键手势与 LED 状态机。
  - `src/mdns.rs`：mDNS 服务。
  - `proto/telemetry.proto`、`src/telemetry.desc`：遥测数据定义与嵌入描述符。

## 环境与命令

本项目使用 Nix 管理开发环境。**所有命令必须通过 `nix develop` 执行**，不要直接假设宿主环境已具备 ESP 工具链。

常用命令：

```bash
# 进入开发环境
nix develop

# 在开发环境中执行单条命令
nix develop -c cargo check
nix develop -c cargo build
nix develop -c cargo build --release

# 烧录并打开串口监视（需要已连接 ESP32-S3 设备与相应权限）
nix develop -c cargo run
```

说明：

- Cargo 目标平台、runner、`build-std` 等已在 `.cargo/config.toml` 中配置。
- Rust 工具链由 `rust-toolchain.toml` 指定为 `esp`。
- ESP-IDF 版本由 `.cargo/config.toml` 中 `ESP_IDF_VERSION = "v5.5.3"` 固定。
- `cargo fmt` / `cargo clippy` 可按需使用，但本仓库不强制要求作为必须流程；如运行 clippy，注意目标平台为 `xtensa-esp32s3-espidf`。

## 编码规则

### 1. 函数式风格

- 优先使用纯函数、表达式导向代码和清晰的数据转换。
- 在可读性良好的前提下，优先使用迭代器、组合子和 `map` / `and_then` / `?` 等方式表达逻辑，避免不必要的命令式分支与样板代码。
- 在模块边界隔离副作用（I2C/SPI/GPIO/网络/文件系统/日志/线程同步等）；核心数据转换逻辑尽量保持可测试、可推理。
- 避免不必要的可变状态和共享可变性。仅在硬件驱动、FreeRTOS/线程同步、ESP-IDF 接口要求时使用 `mut`、`Arc<Mutex<_>>`、`Atomic*` 等。
- 新增代码应遵循现有模块职责划分，不将无关逻辑堆入 `main.rs`。

### 2. 报错与日志使用英文

- **所有新增或修改的错误信息必须使用英文**，包括但不限于：
  - `anyhow!("...")`
  - `.context("...")` / `.with_context(|| "...")`
  - `error!` / `warn!` / `info!` 中表达失败、异常、校验错误的消息
  - HTTP API 返回给客户端的错误消息
- 日志与错误信息应具体、可定位，说明失败对象与原因，例如 `"Failed to initialize MPU6050: ..."`。
- 除非用户明确要求，否则不要大规模改写现有中文注释；但新代码中的错误/失败消息必须保持英文。

## 项目约定

### 错误处理

- 可失败操作统一优先使用 `anyhow::Result`。
- 对外部 I/O、硬件初始化、网络、文件系统、序列化等失败补充 `.context(...)`，保留错误链。
- 可恢复问题使用 `warn!`，影响功能的失败使用 `error!`，正常状态变化使用 `info!`。
- 避免吞掉错误；确需忽略时应有明确理由，且不能隐藏关键故障。

### 并发与实时性

- 遵循现有并发模型：`Arc<AtomicBool/AtomicU32/Mutex>`、`std::sync::mpsc::sync_channel`、`esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration`。
- 不得在高优先级采样路径中引入阻塞 I/O、耗时分配或不必要的锁竞争。
- 修改线程优先级、核心绑定、队列容量、采样周期时，需评估对实时性、丢帧、内存占用和 SD 写入的影响。

### 数据格式与兼容性

- `SensorFrame` 的 Protobuf 编码必须与 `proto/telemetry.proto` 字段语义和编号保持一致，并与嵌入的 `src/telemetry.desc` 兼容。
- MCAP 会话文件命名遵循 `session_XXXX.mcap` 模式；涉及录制文件读取/删除时必须校验文件名，防止路径穿越。
- 修改遥测字段、单位、坐标系或时间戳语义时，应同步检查编码、MCAP schema、API 状态输出和相关文档。

### Web/API 与安全

- HTTP API 响应保持 JSON 格式，遵循现有 Basic Auth/开放模式行为。
- 涉及 `/sdcard` 文件访问的接口必须限制在合法会话文件范围内，复用或保持与 `is_session_file_name` 等校验一致的安全边界。
- 不要提交真实 WiFi 密码、认证凭据、令牌或设备私密信息。

## Agent 工作流

- 修改前先阅读相关模块与调用链，保持改动小而聚焦。
- 优先复用现有模式与抽象，避免无关重构。
- 涉及硬件行为的修改，应在说明中注明验证通常需要实际 ESP32-S3、传感器、SD 卡或网络环境；在无法实机验证时明确说明已执行的静态检查（如 `nix develop -c cargo check`）。
- 不创建无关文件；仅在用户明确要求时生成计划/文档文件。
