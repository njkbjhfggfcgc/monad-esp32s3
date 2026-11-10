#![allow(dead_code)]

use std::cell::RefCell;
use std::thread::sleep;
use std::time::Duration;

use anyhow::{anyhow, Context, Result};
use esp_idf_svc::hal::delay::BLOCK;
use esp_idf_svc::hal::i2c::I2cDriver;
use log::info;

pub const ADS1115_I2C_ADDR_GND: u8 = 0x48; // ADDR 接 GND
pub const ADS1115_I2C_ADDR_VDD: u8 = 0x49; // ADDR 接 VDD
pub const ADS1115_I2C_ADDR_SDA: u8 = 0x4A; // ADDR 接 SDA
pub const ADS1115_I2C_ADDR_SCL: u8 = 0x4B; // ADDR 接 SCL

// 寄存器指针
const REG_CONVERSION: u8 = 0x00;
const REG_CONFIG: u8 = 0x01;
const REG_LO_THRESH: u8 = 0x02;
const REG_HI_THRESH: u8 = 0x03;

/// 模拟输入通道 (单端模式，相对于 GND)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Channel {
    Ain0 = 0, // A0
    Ain1 = 1, // A1
    Ain2 = 2, // A2
    Ain3 = 3, // A3
}

impl Channel {
    /// 获取对应 MUX 的寄存器配置位 (bits 14:12)
    pub fn mux_bits(self) -> u16 {
        match self {
            Channel::Ain0 => 0b100 << 12,
            Channel::Ain1 => 0b101 << 12,
            Channel::Ain2 => 0b110 << 12,
            Channel::Ain3 => 0b111 << 12,
        }
    }
}

/// 可编程增益放大器 (PGA) 配置
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PgaGain {
    Fs6_144V = 0, // ±6.144V (1 LSB = 0.1875 mV)
    Fs4_096V = 1, // ±4.096V (1 LSB = 0.125 mV) - 最推荐用于 3.3V 供电传感器
    Fs2_048V = 2, // ±2.048V (1 LSB = 0.0625 mV)
    Fs1_024V = 3, // ±1.024V (1 LSB = 0.03125 mV)
    Fs0_512V = 4, // ±0.512V (1 LSB = 0.015625 mV)
    Fs0_256V = 5, // ±0.256V (1 LSB = 0.0078125 mV)
}

impl PgaGain {
    pub fn pga_bits(self) -> u16 {
        (self as u16) << 9
    }

    pub fn full_scale_voltage(self) -> f32 {
        match self {
            PgaGain::Fs6_144V => 6.144,
            PgaGain::Fs4_096V => 4.096,
            PgaGain::Fs2_048V => 2.048,
            PgaGain::Fs1_024V => 1.024,
            PgaGain::Fs0_512V => 0.512,
            PgaGain::Fs0_256V => 0.256,
        }
    }

    pub fn lsb_voltage(self) -> f32 {
        self.full_scale_voltage() / 32768.0
    }
}

/// 数据采样率 (Data Rate)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataRate {
    Sps8 = 0b000 << 5,
    Sps16 = 0b001 << 5,
    Sps32 = 0b010 << 5,
    Sps64 = 0b011 << 5,
    Sps128 = 0b100 << 5,
    Sps250 = 0b101 << 5,
    Sps475 = 0b110 << 5,
    Sps860 = 0b111 << 5, // 860 SPS (~1.16 ms 转换时间)
}

/// ADS1115 驱动
pub struct Ads1115<'a, 'd> {
    i2c: &'a RefCell<I2cDriver<'d>>,
    addr: u8,
    gain: PgaGain,
    data_rate: DataRate,
    max_stroke_mm: f32,
    supply_voltage: f32,
}

impl<'a, 'd> Ads1115<'a, 'd> {
    /// 创建 ADS1115 驱动实例
    pub fn new(
        i2c: &'a RefCell<I2cDriver<'d>>,
        addr: u8,
        gain: PgaGain,
        data_rate: DataRate,
        max_stroke_mm: f32,
        supply_voltage: f32,
    ) -> Self {
        Self {
            i2c,
            addr,
            gain,
            data_rate,
            max_stroke_mm,
            supply_voltage,
        }
    }

    /// 初始化并验证通信
    pub fn init(&mut self) -> Result<()> {
        info!(
            "Initializing ADS1115 at I2C address 0x{:02X} (Gain: {:?}, Rate: {:?})...",
            self.addr, self.gain, self.data_rate
        );

        // 尝试读取一次 Config 寄存器，验证设备是否存在
        let _ = self.read_reg16(REG_CONFIG).context(
            "Failed to read from ADS1115 - please check wiring (SCL=GPIO1, SDA=GPIO14, ADDR=GND)",
        )?;

        info!("ADS1115 initialized successfully.");
        Ok(())
    }

    /// 立即触发指定通道单次转换 (零等待，仅单次 I2C 写入，耗时 < 70µs)
    pub fn trigger_conversion(&mut self, channel: Channel) -> Result<()> {
        let config: u16 = 0x8000 // OS = 1
            | channel.mux_bits()
            | self.gain.pga_bits()
            | 0x0100 // Single-shot mode
            | (self.data_rate as u16)
            | 0x0003; // Disable comparator
        self.write_reg16(REG_CONFIG, config)
            .context("failed to trigger ADS1115 conversion")
    }

    /// 读取上一次转换寄存器的数值 (零等待，仅单次 I2C 读取，耗时 < 70µs)
    pub fn read_last_conversion(&mut self) -> Result<i16> {
        let raw = self.read_reg16(REG_CONVERSION)?;
        Ok(raw as i16)
    }

    /// 极速非阻塞交替采样流水线：专为 400Hz 高频主循环设计
    /// 利用 ADS1115 在后台硬件转换（耗时约 1.16ms），各帧之间无任何阻塞等待！
    /// 偶数帧读取 A0 结果并启动 A1 转换；奇数帧读取 A1 结果并启动 A0 转换。
    /// 总体每次调用仅花费约 140µs I2C 交互时间，两通道各自以 200Hz 刷新！
    pub fn poll_alternating_displacements(
        &mut self,
        step: &mut u8,
        last_disp1: &mut f32,
        last_disp2: &mut f32,
    ) -> (f32, f32) {
        if *step == 0 {
            // 1. 读取 A0 转换结果 (上一次触发已完成)
            if let Ok(raw) = self.read_last_conversion() {
                let v = (raw.max(0) as f32) * self.gain.lsb_voltage();
                *last_disp1 = self.voltage_to_displacement(v);
            }
            // 2. 触发 A1 转换
            let _ = self.trigger_conversion(Channel::Ain1);
            *step = 1;
        } else {
            // 1. 读取 A1 转换结果 (上一次触发已完成)
            if let Ok(raw) = self.read_last_conversion() {
                let v = (raw.max(0) as f32) * self.gain.lsb_voltage();
                *last_disp2 = self.voltage_to_displacement(v);
            }
            // 2. 触发 A0 转换
            let _ = self.trigger_conversion(Channel::Ain0);
            *step = 0;
        }

        (*last_disp1, *last_disp2)
    }

    /// 单次触发并读取指定通道的原始 16 位有符号值
    pub fn read_channel_raw(&mut self, channel: Channel) -> Result<i16> {
        // 构建 16 位配置寄存器内容:
        // bit 15: OS = 1 (启动单次转换)
        // bit 14:12: MUX = 指定通道
        // bit 11:9: PGA = 增益
        // bit 8: MODE = 1 (单次转换模式)
        // bit 7:5: DR = 采样率 (默认 860 SPS)
        // bit 4: COMP_MODE = 0 (传统比较器)
        // bit 3: COMP_POL = 0 (低电平有效)
        // bit 2: COMP_LAT = 0 (不锁存)
        // bit 1:0: COMP_QUE = 0b11 (禁用比较器，ALERT 引脚高阻态)
        let config: u16 = 0x8000 // OS = 1
            | channel.mux_bits()
            | self.gain.pga_bits()
            | 0x0100 // Single-shot mode
            | (self.data_rate as u16)
            | 0x0003; // Disable comparator

        // 写入配置触发单次采样
        self.write_reg16(REG_CONFIG, config)
            .context("failed to write ADS1115 config")?;

        // 860 SPS 下单次转换时间约为 1.16ms。
        // 等待转换完成 (检测 OS bit 为 1，或直接延时 1.5ms)
        let wait_timeout = Duration::from_millis(5);
        let start = std::time::Instant::now();
        loop {
            sleep(Duration::from_micros(600));
            let cfg = self.read_reg16(REG_CONFIG)?;
            if (cfg & 0x8000) != 0 {
                // OS 位变为 1，表示转换完成
                break;
            }
            if start.elapsed() > wait_timeout {
                return Err(anyhow!("ADS1115 conversion timeout on channel {:?}", channel));
            }
        }

        // 读取转换结果 (16 位有符号整数)
        let raw = self.read_reg16(REG_CONVERSION)?;
        Ok(raw as i16)
    }

    /// 读取指定通道的电压值 (V)
    pub fn read_channel_voltage(&mut self, channel: Channel) -> Result<f32> {
        let raw = self.read_channel_raw(channel)?;
        // 若为负数 (地电平噪声)，归零
        let raw_clamped = raw.max(0);
        let voltage = (raw_clamped as f32) * self.gain.lsb_voltage();
        Ok(voltage)
    }

    /// 将电压值转换为物理位移量 (mm)
    pub fn voltage_to_displacement(&self, voltage: f32) -> f32 {
        if self.supply_voltage <= 0.0 {
            return 0.0;
        }
        let ratio = (voltage / self.supply_voltage).clamp(0.0, 1.0);
        ratio * self.max_stroke_mm
    }

    /// 一次性读取两个线性位移传感器的物理位移 (mm)
    /// 返回 `(disp1_mm, disp2_mm)`
    pub fn read_displacements(&mut self) -> Result<(f32, f32)> {
        // 读取 A0 通道 (位移传感器 1)
        let v0 = self.read_channel_voltage(Channel::Ain0)?;
        let disp1_mm = self.voltage_to_displacement(v0);

        // 读取 A1 通道 (位移传感器 2)
        let v1 = self.read_channel_voltage(Channel::Ain1)?;
        let disp2_mm = self.voltage_to_displacement(v1);

        Ok((disp1_mm, disp2_mm))
    }

    fn write_reg16(&mut self, reg: u8, value: u16) -> Result<()> {
        let bytes = [reg, (value >> 8) as u8, (value & 0xFF) as u8];
        self.i2c
            .borrow_mut()
            .write(self.addr, &bytes, BLOCK)
            .map_err(|e| anyhow!("I2C write16 error reg 0x{:02X}: {:?}", reg, e))
    }

    fn read_reg16(&mut self, reg: u8) -> Result<u16> {
        let mut buf = [0u8; 2];
        self.i2c
            .borrow_mut()
            .write_read(self.addr, &[reg], &mut buf, BLOCK)
            .map_err(|e| anyhow!("I2C read16 error reg 0x{:02X}: {:?}", reg, e))?;
        Ok(u16::from_be_bytes(buf))
    }
}
