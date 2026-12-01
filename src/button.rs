#![allow(dead_code)]

use std::sync::{Arc, Mutex};
use std::time::Duration;

use esp_idf_svc::hal::gpio::{Input, Output, PinDriver};
use log::{info, warn};

use crate::web::{RecordControl, WifiManager};

/// 按键电平配置: 硬件按下输出 3.3V 高电平 (Active High)
pub const RECORD_BTN_ACTIVE_HIGH: bool = false;

/// 时序阈值 (基于 25ms 轮询 Tick)
pub const TICK_MS: u64 = 25;
pub const DEBOUNCE_STABLE_TICKS: u32 = 2;   // 连续 50ms (2 * 25ms) 稳定才判定电平翻转，彻底过滤物理抖动
pub const DOUBLE_CLICK_GAP_TICKS: u32 = 14; // 350ms (14 * 25ms) 双击等待窗口期
pub const LONG_PRESS_TICKS: u32 = 120;      // 3000ms (120 * 25ms = 3.0 秒) 触发恢复出厂设置
pub const MAX_SHORT_PRESS_TICKS: u32 = 40;  // 1000ms 为有效短按上限 (超过 1 秒未达 3 秒视为中途放弃)

/// 确定性有限状态机状态定义
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GestureState {
    /// 空闲状态，等待按键按下
    Idle,
    /// 第一次按压中，携带当前已持续按住的 tick 数
    FirstPress(u32),
    /// 第一次短按已释放，正在等待双击窗口期 (携带等待 tick 数)
    WaitForSecondClick(u32),
    /// 正在进行第二次按压中 (双击中)
    SecondPress,
    /// 3 秒长按已触发并锁定，等待用户完全松手以防误触短按
    LongPressLocked,
}

/// 工业级多功能按键与指示灯控制器
pub struct ButtonController {
    record_btn_pin: PinDriver<'static, Input>,
    record_led_pin: PinDriver<'static, Output>,
    record_ctrl: Arc<Mutex<RecordControl>>,

    // Layer-1: 50ms 连续电平消抖器
    last_raw_reading: bool,
    stable_reading_ticks: u32,
    debounced_down: bool,

    // Layer-2: 确定性手势状态机
    fsm_state: GestureState,

    // LED 指示灯缓存
    last_led_state: Option<bool>,
}

impl ButtonController {
    pub fn new(
        record_btn_pin: PinDriver<'static, Input>,
        mut record_led_pin: PinDriver<'static, Output>,
        record_ctrl: Arc<Mutex<RecordControl>>,
    ) -> Self {
        let _ = record_led_pin.set_low();
        Self {
            record_btn_pin,
            record_led_pin,
            record_ctrl,
            last_raw_reading: false,
            stable_reading_ticks: 0,
            debounced_down: false,
            fsm_state: GestureState::Idle,
            last_led_state: Some(false),
        }
    }

    /// 每 25ms 轮询一次按键手势与 LED 状态 (由后台监控线程调用)
    pub fn tick(&mut self, wifi_mgr: &mut WifiManager) {
        // ==========================================
        // 1. Layer-1: 连续 50ms 电平消抖滤波器
        // 任何脉冲/毛刺若无法在 50ms 内保持稳定，100% 滤除
        // ==========================================
        let raw_reading = if RECORD_BTN_ACTIVE_HIGH {
            self.record_btn_pin.is_high()
        } else {
            self.record_btn_pin.is_low()
        };

        if raw_reading == self.last_raw_reading {
            self.stable_reading_ticks = self.stable_reading_ticks.saturating_add(1);
            if self.stable_reading_ticks >= DEBOUNCE_STABLE_TICKS {
                self.debounced_down = raw_reading;
            }
        } else {
            self.last_raw_reading = raw_reading;
            self.stable_reading_ticks = 1;
        }

        let is_down = self.debounced_down;

        // ==========================================
        // 2. Layer-2: 确定性手势状态机 (FSM)
        // 单击: 启停录制 (确认为单次短按后执行)
        // 双击: 开关 WiFi AP 与 HTTP 服务 (350ms 内连按两次)
        // 长按 3 秒: 恢复出厂设置（清除 app NVS 配置键并重启）(满 3 秒立即触发)
        // ==========================================
        match self.fsm_state {
            GestureState::Idle => {
                if is_down {
                    self.fsm_state = GestureState::FirstPress(0);
                }
            }

            GestureState::FirstPress(ticks) => {
                if is_down {
                    let next_ticks = ticks.saturating_add(1);
                    if next_ticks >= LONG_PRESS_TICKS {
                        info!("ticks: {}", next_ticks);
                        // 满 3 秒立即触发长按事件，无需等待松手
                        info!("🔘 [Button] GPIO42 Long-pressed (3s)! Factory reset requested...");

                        if let Err(e) = wifi_mgr.factory_reset_app_config() {
                            warn!("Failed to factory reset app config: {:#}", e);
                        }

                        // LED 快速连闪 3 次提供直观物理反馈
                        for _ in 0..3 {
                            let _ = self.record_led_pin.set_high();
                            std::thread::sleep(Duration::from_millis(80));
                            let _ = self.record_led_pin.set_low();
                            std::thread::sleep(Duration::from_millis(80));
                        }
                        self.last_led_state = None; // 强制刷新后续录制指示灯

                        info!("Factory reset complete. Rebooting device...");
                        std::thread::sleep(Duration::from_millis(200));
                        unsafe {
                            esp_idf_svc::sys::esp_restart();
                        }
                        #[allow(unreachable_code)]
                        {
                            self.fsm_state = GestureState::LongPressLocked;
                        }
                    } else {
                        self.fsm_state = GestureState::FirstPress(next_ticks);
                    }
                } else {
                    // 第一次按压释放
                    if ticks <= MAX_SHORT_PRESS_TICKS {
                        // 有效短按释放，进入双击等待窗口
                        self.fsm_state = GestureState::WaitForSecondClick(0);
                    } else {
                        // 中途放弃的按压 (1.0s ~ 3.0s)，直接回归空闲
                        self.fsm_state = GestureState::Idle;
                    }
                }
            }

            GestureState::WaitForSecondClick(gap_ticks) => {
                if is_down {
                    // 350ms 窗口期内检测到第二次按下，立即转移至 SecondPress
                    // 此时单击计时器被彻底阻断销毁，绝对不会误发单击指令
                    self.fsm_state = GestureState::SecondPress;
                } else {
                    let next_gap = gap_ticks.saturating_add(1);
                    if next_gap >= DOUBLE_CLICK_GAP_TICKS {
                        // 350ms 窗口超时无第二击：确认为独占单击！
                        info!("🔘 [Button] GPIO42 Single-clicked! Toggling Recording...");
                        if let Ok(mut ctrl) = self.record_ctrl.lock() {
                            if ctrl.is_recording {
                                info!("🔘 [Button] Record button: Stopping recording requested");
                                ctrl.request = Some(false);
                            } else {
                                info!("🔘 [Button] Record button: Starting recording requested");
                                ctrl.request = Some(true);
                            }
                        }
                        self.fsm_state = GestureState::Idle;
                    } else {
                        self.fsm_state = GestureState::WaitForSecondClick(next_gap);
                    }
                }
            }

            GestureState::SecondPress => {
                if !is_down {
                    // 第二次短按释放：确认为独占双击！
                    info!("🔘 [Button] GPIO42 Double-clicked! Toggling WiFi STA & HTTP API Server...");
                    if let Err(e) = wifi_mgr.toggle() {
                        warn!("Failed to toggle WiFi STA: {:#}", e);
                    }
                    self.fsm_state = GestureState::Idle;
                }
            }

            GestureState::LongPressLocked => {
                if !is_down {
                    // 长按触发后，用户终于松开按键，安全回归空闲，绝不产生多余点击
                    self.fsm_state = GestureState::Idle;
                }
            }
        }

        // ==========================================
        // 4. 闭环同步 GPIO2 录制指示灯 (以真实 is_recording 为准)
        // ==========================================
        if let Ok(ctrl) = self.record_ctrl.try_lock() {
            let is_rec = ctrl.is_recording;
            if self.last_led_state != Some(is_rec) {
                if is_rec {
                    let _ = self.record_led_pin.set_high();
                } else {
                    let _ = self.record_led_pin.set_low();
                }
                self.last_led_state = Some(is_rec);
            }
        }
    }

    /// 退出时确保指示灯安全熄灭
    pub fn shutdown(&mut self) {
        let _ = self.record_led_pin.set_low();
    }
}
