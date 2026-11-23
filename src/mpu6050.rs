#![allow(dead_code)]

use std::cell::RefCell;
use std::thread::sleep;
use std::time::Duration;

use anyhow::{anyhow, Context, Result};
use esp_idf_svc::hal::delay::BLOCK;
use esp_idf_svc::hal::i2c::I2cDriver;
use log::info;

pub const MPU6050_I2C_ADDR_DEFAULT: u8 = 0x68; // AD0 = GND
pub const MPU6050_I2C_ADDR_ALT: u8 = 0x69;     // AD0 = VCC

// MPU-6050 寄存器映射
const REG_SMPLRT_DIV: u8 = 0x19;
const REG_CONFIG: u8 = 0x1A;
const REG_GYRO_CONFIG: u8 = 0x1B;
const REG_ACCEL_CONFIG: u8 = 0x1C;
const REG_FIFO_EN: u8 = 0x23;
const REG_INT_PIN_CFG: u8 = 0x37;
const REG_INT_ENABLE: u8 = 0x38;
const REG_ACCEL_XOUT_H: u8 = 0x3B;
const REG_USER_CTRL: u8 = 0x6A;
const REG_PWR_MGMT_1: u8 = 0x6B;
const REG_PWR_MGMT_2: u8 = 0x6C;
const REG_WHO_AM_I: u8 = 0x75;

const EXPECTED_WHO_AM_I: u8 = 0x68;
const GRAVITY_MSS: f32 = 9.80665;

/// 加速度计量程
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelScale {
    Fs2G = 0,   // ±2g
    Fs4G = 1,   // ±4g
    Fs8G = 2,   // ±8g
    Fs16G = 3,  // ±16g
}

impl AccelScale {
    pub fn sensitivity(self) -> f32 {
        match self {
            AccelScale::Fs2G => 16384.0,
            AccelScale::Fs4G => 8192.0,
            AccelScale::Fs8G => 4096.0,
            AccelScale::Fs16G => 2048.0,
        }
    }

    pub fn reg_value(self) -> u8 {
        (self as u8) << 3
    }
}

/// 陀螺仪量程
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GyroScale {
    Fs250Dps = 0,   // ±250 °/s
    Fs500Dps = 1,   // ±500 °/s
    Fs1000Dps = 2,  // ±1000 °/s
    Fs2000Dps = 3,  // ±2000 °/s
}

impl GyroScale {
    pub fn sensitivity(self) -> f32 {
        match self {
            GyroScale::Fs250Dps => 131.0,
            GyroScale::Fs500Dps => 65.5,
            GyroScale::Fs1000Dps => 32.8,
            GyroScale::Fs2000Dps => 16.4,
        }
    }

    pub fn reg_value(self) -> u8 {
        (self as u8) << 3
    }
}

/// 低通滤波配置 (DLPF)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DlpfConfig {
    Bw260Hz = 0,
    Bw184Hz = 1,
    Bw94Hz = 2,
    Bw44Hz = 3,
    Bw21Hz = 4,
    Bw10Hz = 5,
    Bw5Hz = 6,
}

/// 原始 16 位整型读数
#[derive(Debug, Clone, Copy, Default)]
pub struct ImuRawData {
    pub accel_raw: [i16; 3], // X, Y, Z
    pub temp_raw: i16,
    pub gyro_raw: [i16; 3],  // X, Y, Z
}

/// 经过物理量单位换算的读数
#[derive(Debug, Clone, Copy, Default)]
pub struct ImuData {
    pub accel_g: [f32; 3],     // 单位: g
    pub accel_m_s2: [f32; 3],  // 单位: m/s²
    pub gyro_deg_s: [f32; 3],  // 单位: °/s (已扣除校准零偏)
    pub gyro_rad_s: [f32; 3],  // 单位: rad/s (已扣除校准零偏)
    pub temp_c: f32,           // 单位: ℃
}

/// 互补滤波姿态角
#[derive(Debug, Clone, Copy, Default)]
pub struct Attitude {
    pub roll: f32,   // 横滚角 (deg)
    pub pitch: f32,  // 俯仰角 (deg)
    pub yaw: f32,    // 偏航角 (deg, 陀螺仪相对积分)
}

/// 互补滤波器
pub struct ComplementaryFilter {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    alpha: f32,
    initialized: bool,
}

impl ComplementaryFilter {
    pub fn new(alpha: f32) -> Self {
        Self {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            alpha,
            initialized: false,
        }
    }

    pub fn update(&mut self, accel_g: [f32; 3], gyro_deg_s: [f32; 3], dt_s: f32) -> Attitude {
        let ax = accel_g[0];
        let ay = accel_g[1];
        let az = accel_g[2];

        // 由加速度计计算倾角
        let acc_roll = ay.atan2(az).to_degrees();
        let acc_pitch = (-ax).atan2((ay * ay + az * az).sqrt()).to_degrees();

        if !self.initialized {
            // 首帧直接用加速度计初始化 roll 和 pitch
            self.roll = acc_roll;
            self.pitch = acc_pitch;
            self.yaw = 0.0;
            self.initialized = true;
        } else {
            // 互补滤波融合
            self.roll = self.alpha * (self.roll + gyro_deg_s[0] * dt_s) + (1.0 - self.alpha) * acc_roll;
            self.pitch = self.alpha * (self.pitch + gyro_deg_s[1] * dt_s) + (1.0 - self.alpha) * acc_pitch;
            self.yaw += gyro_deg_s[2] * dt_s;
        }

        Attitude {
            roll: self.roll,
            pitch: self.pitch,
            yaw: self.yaw,
        }
    }
}

/// MPU6050 驱动
pub struct Mpu6050<'a, 'd> {
    i2c: &'a RefCell<I2cDriver<'d>>,
    addr: u8,
    accel_scale: AccelScale,
    gyro_scale: GyroScale,
    gyro_offset_dps: [f32; 3],
    filter: ComplementaryFilter,
}

impl<'a, 'd> Mpu6050<'a, 'd> {
    /// 创建 MPU6050 驱动实例
    pub fn new(i2c: &'a RefCell<I2cDriver<'d>>, addr: u8) -> Self {
        Self {
            i2c,
            addr,
            accel_scale: AccelScale::Fs8G,
            gyro_scale: GyroScale::Fs250Dps,
            gyro_offset_dps: [0.0, 0.0, 0.0],
            filter: ComplementaryFilter::new(0.94), //mpu剧烈抖动，将alpha值改为0.94以减少陀螺仪误差的影响
        }
    }

    /// 初始化 MPU6050
    pub fn init(
        &mut self,
        accel_scale: AccelScale,
        gyro_scale: GyroScale,
        dlpf: DlpfConfig,
        smplrt_div: u8,
    ) -> Result<()> {
        // 1. 检查器件 ID
        let who_am_i = self.who_am_i()?;
        if who_am_i != EXPECTED_WHO_AM_I {
            return Err(anyhow!(
                "Invalid MPU6050 WHO_AM_I: 0x{:02X} (expected 0x{:02X})",
                who_am_i,
                EXPECTED_WHO_AM_I
            ));
        }
        info!("MPU6050 found, WHO_AM_I = 0x{:02X}", who_am_i);

        // 2. 复位芯片
        self.write_reg(REG_PWR_MGMT_1, 0x80)
            .context("failed to reset MPU6050")?;
        sleep(Duration::from_millis(100));

        // 3. 唤醒并设置时钟源为 PLL with X Gyro (0x01)
        self.write_reg(REG_PWR_MGMT_1, 0x01)
            .context("failed to wake MPU6050 and set clock")?;
        // 关键：给陀螺仪驱动和内部 PLL 充足的时间完成振荡起振与时钟锁定 (至少 60ms)
        sleep(Duration::from_millis(60));

        // 4. 使能全部轴 (PWR_MGMT_2 = 0x00)
        self.write_reg(REG_PWR_MGMT_2, 0x00)
            .context("failed to enable all axes")?;

        // 5. 设置采样率分频
        self.write_reg(REG_SMPLRT_DIV, smplrt_div)
            .context("failed to set SMPLRT_DIV")?;

        // 6. 配置数字低通滤波器 (DLPF)
        self.write_reg(REG_CONFIG, dlpf as u8)
            .context("failed to set DLPF")?;

        // 7. 配置陀螺仪量程
        self.write_reg(REG_GYRO_CONFIG, gyro_scale.reg_value())
            .context("failed to set gyro range")?;

        // 8. 配置加速度计量程
        self.write_reg(REG_ACCEL_CONFIG, accel_scale.reg_value())
            .context("failed to set accel range")?;

        // 9. 禁用 FIFO 与从机 I2C 中断，确保 AUX 旁路关闭 (切勿配置 0x02 以免将主总线与浮空的 AUX 导通)
        let _ = self.write_reg(REG_FIFO_EN, 0x00);
        let _ = self.write_reg(REG_INT_ENABLE, 0x00);
        let _ = self.write_reg(REG_USER_CTRL, 0x00);
        let _ = self.write_reg(REG_INT_PIN_CFG, 0x00);

        self.accel_scale = accel_scale;
        self.gyro_scale = gyro_scale;

        info!(
            "MPU6050 initialized: Accel {:?}, Gyro {:?}, DLPF {:?}",
            accel_scale, gyro_scale, dlpf
        );

        Ok(())
    }

    /// 启用硬件数据就绪中断 (Data Ready Interrupt)
    /// 配置 INT 引脚为推挽输出、高电平有效、电平锁存、并在读取数据后自动清除
    pub fn enable_data_ready_interrupt(&mut self) -> Result<()> {
        sleep(Duration::from_millis(10));
        let mut last_err = None;

        for attempt in 1..=3 {
            // 0x10: Active High, Push-Pull, 50µs 脉冲模式 (LATCH_INT_EN = 0, 自动归零避免电平锁死), Clear on any read (INT_RD_CLEAR = 1)
            let res = self.write_reg(REG_INT_PIN_CFG, 0x10)
                .context("failed to configure INT_PIN_CFG")
                .and_then(|_| {
                    self.write_reg(REG_INT_ENABLE, 0x01)
                        .context("failed to enable DATA_RDY_INT")
                });

            match res {
                Ok(_) => {
                    info!("MPU6050 data ready interrupt enabled (Active High, 50µs Pulse, Auto-clear on read)");
                    return Ok(());
                }
                Err(e) => {
                    log::warn!("Attempt {}/3 to enable MPU6050 interrupt failed: {:#}", attempt, e);
                    last_err = Some(e);
                    sleep(Duration::from_millis(20));
                }
            }
        }

        Err(last_err.unwrap_or_else(|| anyhow!("Failed to enable MPU6050 interrupt after 3 retries")))
    }

    /// 读取 WHO_AM_I 寄存器
    pub fn who_am_i(&mut self) -> Result<u8> {
        self.read_reg(REG_WHO_AM_I)
            .context("failed to read WHO_AM_I")
    }

    /// 在静止状态下校准陀螺仪零偏
    pub fn calibrate_gyro(&mut self, samples: usize) -> Result<()> {
        info!("Calibrating gyro offsets (keep device still)...");
        let mut sum = [0.0f32; 3];
        let sensitivity = self.gyro_scale.sensitivity();
        let mut valid_samples = 0usize;

        // 预热 20ms 等待前置采样稳定
        sleep(Duration::from_millis(20));

        for i in 0..samples {
            // 对每个采样尝试读取，如果单次失败支持重试 1 次
            let raw_res = self.read_raw().or_else(|_| {
                sleep(Duration::from_millis(5));
                self.read_raw()
            });

            match raw_res {
                Ok(raw) => {
                    sum[0] += (raw.gyro_raw[0] as f32) / sensitivity;
                    sum[1] += (raw.gyro_raw[1] as f32) / sensitivity;
                    sum[2] += (raw.gyro_raw[2] as f32) / sensitivity;
                    valid_samples += 1;
                }
                Err(e) => {
                    log::warn!("Calibration sample #{}/{} skipped due to I2C error: {:#}", i + 1, samples, e);
                }
            }
            sleep(Duration::from_millis(10));
            if (i + 1) % 50 == 0 {
                info!("Calibration progress: {}/{}", i + 1, samples);
            }
        }

        if valid_samples > 0 {
            let n = valid_samples as f32;
            self.gyro_offset_dps = [sum[0] / n, sum[1] / n, sum[2] / n];
            info!(
                "Gyro calibration complete ({} samples). Offsets: X={:.2}°/s, Y={:.2}°/s, Z={:.2}°/s",
                valid_samples, self.gyro_offset_dps[0], self.gyro_offset_dps[1], self.gyro_offset_dps[2]
            );
            Ok(())
        } else {
            self.gyro_offset_dps = [0.0, 0.0, 0.0];
            log::warn!("Gyro calibration could not obtain valid samples; offsets reset to zero.");
            Ok(())
        }
    }

    /// 连续突发读取 14 字节原始数据
    pub fn read_raw(&mut self) -> Result<ImuRawData> {
        let mut buf = [0u8; 14];
        self.read_bytes(REG_ACCEL_XOUT_H, &mut buf)
            .context("failed to read IMU 14-byte sensor data")?;

        let accel_raw = [
            i16::from_be_bytes([buf[0], buf[1]]),
            i16::from_be_bytes([buf[2], buf[3]]),
            i16::from_be_bytes([buf[4], buf[5]]),
        ];
        let temp_raw = i16::from_be_bytes([buf[6], buf[7]]);
        let gyro_raw = [
            i16::from_be_bytes([buf[8], buf[9]]),
            i16::from_be_bytes([buf[10], buf[11]]),
            i16::from_be_bytes([buf[12], buf[13]]),
        ];

        Ok(ImuRawData {
            accel_raw,
            temp_raw,
            gyro_raw,
        })
    }

    /// 读取并换算物理单位数据 (扣除零偏)
    pub fn read(&mut self) -> Result<ImuData> {
        let raw = self.read_raw()?;

        let a_sens = self.accel_scale.sensitivity();
        let ax_g = (raw.accel_raw[0] as f32) / a_sens;
        let ay_g = (raw.accel_raw[1] as f32) / a_sens;
        let az_g = (raw.accel_raw[2] as f32) / a_sens;

        let g_sens = self.gyro_scale.sensitivity();
        let gx_dps = (raw.gyro_raw[0] as f32) / g_sens - self.gyro_offset_dps[0];
        let gy_dps = (raw.gyro_raw[1] as f32) / g_sens - self.gyro_offset_dps[1];
        let gz_dps = (raw.gyro_raw[2] as f32) / g_sens - self.gyro_offset_dps[2];

        // 芯片规格书温度公式: Temperature in °C = (TEMP_OUT Register Value as signed 16-bit) / 340 + 36.53
        let temp_c = (raw.temp_raw as f32) / 340.0 + 36.53;

        Ok(ImuData {
            accel_g: [ax_g, ay_g, az_g],
            accel_m_s2: [
                ax_g * GRAVITY_MSS,
                ay_g * GRAVITY_MSS,
                az_g * GRAVITY_MSS,
            ],
            gyro_deg_s: [gx_dps, gy_dps, gz_dps],
            gyro_rad_s: [
                gx_dps.to_radians(),
                gy_dps.to_radians(),
                gz_dps.to_radians(),
            ],
            temp_c,
        })
    }

    /// 读取 IMU 数据并更新姿态角 (Roll, Pitch, Yaw)
    pub fn read_and_update_attitude(&mut self, dt_s: f32) -> Result<(ImuData, Attitude)> {
        let data = self.read()?;
        let attitude = self.filter.update(data.accel_g, data.gyro_deg_s, dt_s);
        Ok((data, attitude))
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<()> {
        self.i2c
            .borrow_mut()
            .write(self.addr, &[reg, val], BLOCK)
            .map_err(|e| anyhow!("I2C write error reg 0x{:02X}: {:?}", reg, e))
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8> {
        let mut buf = [0u8; 1];
        self.i2c
            .borrow_mut()
            .write_read(self.addr, &[reg], &mut buf, BLOCK)
            .map_err(|e| anyhow!("I2C read error reg 0x{:02X}: {:?}", reg, e))?;
        Ok(buf[0])
    }

    fn read_bytes(&mut self, reg: u8, buf: &mut [u8]) -> Result<()> {
        self.i2c
            .borrow_mut()
            .write_read(self.addr, &[reg], buf, BLOCK)
            .map_err(|e| anyhow!("I2C read_bytes error reg 0x{:02X}: {:?}", reg, e))
    }
}
