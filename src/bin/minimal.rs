#![no_std]
#![no_main]

use embassy_time::{Duration, Timer};
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use log::info;

extern crate alloc;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(_spawner: embassy_executor::Spawner) -> ! {
    esp_println::logger::init_logger(log::LevelFilter::Info);

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let _peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 73744);

    let timg0 = esp_hal::timer::timg::TimerGroup::new(_peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, _peripherals.FROM_CPU_INTR0);

    info!("minimal: boot ok, entering loop");

    let mut n: u32 = 0;
    loop {
        info!("minimal: alive {n}");
        n = n.wrapping_add(1);
        Timer::after(Duration::from_millis(1000)).await;
    }
}
