use anyhow::Result;
use esp_idf_svc::fs::fatfs::Fatfs;
use esp_idf_svc::hal::gpio;
use esp_idf_svc::hal::sd::mmc::{SdMmc, SdMmcHostConfiguration, SdMmcHostDriver};
use esp_idf_svc::hal::sd::{SdCardConfiguration, SdCardDriver};
use esp_idf_svc::io::vfs::MountedFatfs;

pub struct SdCard {
    sd_card_driver: SdCardDriver<SdMmcHostDriver<'static>>,
}

impl SdCard {
    pub fn new<SDMMC, CLK, CMD, D0>(sdmmc: SDMMC, clk: CLK, cmd: CMD, d0: D0) -> Result<Self>
    where
        SDMMC: SdMmc + 'static,
        CLK: gpio::OutputPin + 'static,
        CMD: gpio::OutputPin + 'static,
        D0: gpio::InputPin + gpio::OutputPin + 'static,
    {
        let sd_card_driver = SdCardDriver::new_mmc(
            SdMmcHostDriver::new_1bit(
                sdmmc,
                clk,
                cmd,
                d0,
                None::<gpio::AnyIOPin>,
                None::<gpio::AnyIOPin>,
                &SdMmcHostConfiguration::new(),
            )?,
            &SdCardConfiguration::new(),
        )?;
        Ok(SdCard { sd_card_driver })
    }

    pub fn mount(
        self,
        file_path: &str,
    ) -> Result<MountedFatfs<Fatfs<SdCardDriver<SdMmcHostDriver<'static>>>>> {
        let mounted =
            MountedFatfs::mount(Fatfs::new_sdcard(0, self.sd_card_driver)?, file_path, 4)?;
        Ok(mounted)
    }
}
// impl SdCard {
//     pub fn new(peripherals: Peripherals) -> Result<Self>
//     {
//         let sd_card_driver = SdCardDriver::new_mmc(
//             SdMmcHostDriver::new_1bit(
//                 peripherals.sdmmc1,
//                 peripherals.pins.gpio38,
//                 peripherals.pins.gpio39,
//                 peripherals.pins.gpio40,
//                 None::<gpio::AnyIOPin>,
//                 None::<gpio::AnyIOPin>,
//                 &SdMmcHostConfiguration::new(),
//             )?,
//             &SdCardConfiguration::new(),
//         )?;
//         Ok(SdCard { sd_card_driver })
//     }

//     pub fn mount(
//         self,
//         file_path: &str,
//     ) -> Result<MountedFatfs<Fatfs<SdCardDriver<SdMmcHostDriver<'static>>>>> {
//         let mounted = MountedFatfs::mount(Fatfs::new_sdcard(0, self.sd_card_driver)?, file_path, 4)?;
//         Ok(mounted)
//     }
// }
