#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::fmt::Write;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtag;

use defmt::{Display2Format, error, info};
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::i2c::master::{Config, I2c};
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use esp_println as _;
use mint::{Quaternion, Vector3};

pub const BNO085_ADDRESS: u8 = 0x4A;
pub const SH2_CONTROL_CHANNEL: u8 = 2;
// address for the game rotation vector
pub const SENSOR_REPORT_ID_ROTATION_VECTOR: u8 = 0x08;

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    error!("{}", panic_info);
    loop {}
}

extern crate alloc;

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

fn get_angular_velocity_from_quat(
    previous_quat: Quaternion<f32>,
    current_quat: Quaternion<f32>,
    dt: f32,
) -> Vector3<f32> {
    // conjugate previous quaternion
    let previous_w = previous_quat.s;
    let previous_x = -previous_quat.v.x;
    let previous_y = -previous_quat.v.y;
    let previous_z = -previous_quat.v.z;

    // multiply current quat by the conjugate of previous quaternion
    let diff_x =
        current_quat.s * previous_x + current_quat.v.x * previous_w + current_quat.v.y * previous_z
            - current_quat.v.z * previous_y;
    let diff_y = current_quat.s * previous_y - current_quat.v.x * previous_z
        + current_quat.v.y * previous_w
        + current_quat.v.z * previous_x;
    let diff_z = current_quat.s * previous_z + current_quat.v.x * previous_y
        - current_quat.v.y * previous_x
        + current_quat.v.z * previous_w;

    // scale by 2 / dt
    let scale = 2.0 / dt;
    let vel_x = diff_x * scale;
    let vel_y = diff_y * scale;
    let vel_z = diff_z * scale;

    Vector3::<f32> {
        x: vel_x,
        y: vel_y,
        z: vel_z,
    }
}

async fn enable_rotation_vector<I2C>(i2c: &mut I2C) -> Result<(), I2C>
where
    I2C: embedded_hal_async::i2c::I2c,
{
    let tx_buf = [
        21,
        0,                                // [0,1] Total packet length (21 bytes)
        SH2_CONTROL_CHANNEL,              // [2]   Channel 2 (Control Channel)
        0,                                // [3]   Your dynamically tracked sequence number
        0xFD,                             // [4]   Report ID: Set Feature Command
        SENSOR_REPORT_ID_ROTATION_VECTOR, // [5]   Feature Report ID: Absolute Rotation Vector
        0,                                // [6]   Change flags (0 = default)
        0,
        0,
        // Requested Report Interval in microseconds (10,000 us = 100Hz)
        // 10,000 in hex is 0x00002710 -> Little Endian: [0x10, 0x27, 0x00, 0x00]
        0x10, // for 100hz
        0x27,
        0x00,
        0x00, // [9,10,11,12]
        0,
        0,
        0,
        0, // [13,14,15,16] Sensor-specific config word (0)
        0,
        0,
        0,
        0, // [17,18,19,20] Sensor-specific config word (0)
    ];

    match i2c.write(BNO085_ADDRESS, &tx_buf).await {
        Ok(_) => {
            info!("rotation vector enabled!");
        }
        Err(_e) => {
            info!("error enabling rotation vector");
        }
    }

    Ok(())
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // generator version: 1.4.0
    // generator parameters: -o esp32c6 -o esp32c6-mini-1 -o unstable-hal -o embassy -o alloc -o defmt -o helix

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let mut serial = UsbSerialJtag::new(peripherals.USB_DEVICE);

    // The following pins are used to bootstrap the chip. They are available
    // for use, but check the datasheet of the module for more information on them.
    // - GPIO4
    // - GPIO5
    // - GPIO8
    // - GPIO9
    // - GPIO15
    // These GPIO pins are in use by some feature of the module and should not be used.
    let _gpio24 = peripherals.GPIO24;
    let _gpio25 = peripherals.GPIO25;
    let _gpio26 = peripherals.GPIO26;
    let _gpio27 = peripherals.GPIO27;
    let _gpio28 = peripherals.GPIO28;
    let _gpio29 = peripherals.GPIO29;
    let _gpio30 = peripherals.GPIO30;

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 65536);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    let sda = peripherals.GPIO22;
    let scl = peripherals.GPIO23;

    let i2c_config = Config::default().with_frequency(Rate::from_khz(100));

    let mut i2c = I2c::new(peripherals.I2C0, i2c_config)
        .unwrap()
        .with_sda(sda)
        .with_scl(scl)
        .into_async();

    Timer::after(Duration::from_millis(500)).await;

    writeln!(serial, "Embassy initialized!").unwrap();
    // info!("Embassy initialized!");

    let seq: u8 = 0;
    loop {
        info!("looping within boot sequence");

        let mut boot_buffer = [0u8; 32];
        match i2c.read(BNO085_ADDRESS, &mut boot_buffer) {
            Ok(_) => {
                writeln!(serial, "boot packet received!: {:?}", boot_buffer).unwrap();

                match boot_buffer[2] {
                    2 => {
                        writeln!(serial, "BNO085 has booted successfully with seq: {}", seq)
                            .unwrap();
                        break;
                    }
                    3 => {
                        writeln!(serial, "breaking loop since data from ch 3").unwrap();
                        break;
                    }
                    _ => {
                        writeln!(serial, "not 2 or 3!").unwrap();
                        continue;
                    }
                }
            }
            Err(_) => {
                writeln!(serial, "not ready yet!").unwrap();
                Timer::after(Duration::from_micros(10)).await;
            }
        }
        Timer::after(Duration::from_micros(10)).await;
    }

    // TODO: Spawn some tasks
    let _ = spawner;

    // enable rotation vector
    writeln!(serial, "about to enable the rotation vector!").unwrap();
    if let Err(_e) = enable_rotation_vector(&mut i2c).await {
        writeln!(serial, "failed to enable!").unwrap();
    }

    Timer::after_millis(200).await;

    // to keep track of current and previous quaternion to calculate the angular velocity
    let mut current_quat: Quaternion<f32> = Quaternion {
        v: Vector3::<f32> {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        s: 0.0,
    };
    let mut previous_quat: Quaternion<f32> = Quaternion {
        v: Vector3::<f32> {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        s: 0.0,
    };

    let mut count = 0;
    loop {
        // add inside main data loop
        let mut header_buf = [0u8; 4];
        if let Err(e) = i2c.read_async(BNO085_ADDRESS, &mut header_buf).await {
            writeln!(serial, "failed to read SHTP header: {:?}", e).unwrap();
        }

        // 2) - parse out the exact length from the header
        let remaining_len =
            ((u16::from_le_bytes([header_buf[0], header_buf[1]])) & 0x7FFF) as usize;

        // invalid packet length, we move to next loop
        if remaining_len < 4 || remaining_len > 256 {
            continue;
        }

        // 3) - dynamically read the rest of the packet ----
        let mut channel_buffer = [0u8; 256];

        // read exactly how many bytes the sensor told us it has left
        if let Err(e) = i2c
            .read_async(BNO085_ADDRESS, &mut channel_buffer[..remaining_len])
            .await
        {
            writeln!(
                serial,
                "failed to read remaining {} bytes: {:?}",
                remaining_len, e
            )
            .unwrap();
            continue;
        }

        let payload = &channel_buffer[..remaining_len];

        if payload.len() < 5 || payload[2] != 3 {
            writeln!(serial, "skipping channel {:?} packet", payload.get(2)).unwrap();
            continue;
        }

        let mut index = 4;

        while index < payload.len() {
            let report_id = channel_buffer[index];

            let len = match report_id {
                0xFA | 0xFB => 5,         // 0xFA is timestamp rebase, 0xFB is base timestamp
                0x01..=0x04 | 0x06 => 10, // 0x01 is accelerometer, 0x04 is linear acceleration, 0x06 is gravity
                0x05 => 14,               // 0x05 is rotation vector
                0x07 => 16,               // uncalibrated gyro
                0x08 => 12,               // game rotation vector (no accuracy field)
                _ => {
                    writeln!(serial, "unknown report, dropping packet!").unwrap();
                    break;
                }
            };

            // if is game rotation vector
            if report_id == 0x08 {
                let r = &payload[index..index + len];
                let q = |o: usize| i16::from_le_bytes([r[o], r[o + 1]]) as f32 / 16384.0;
                let (qi, qj, qk, qw) = (q(4), q(6), q(8), q(10));

                // use the previous and current qi, qj, qk to calculate angular velocity
                if count > 0 {
                    current_quat.v = Vector3::<f32> {
                        x: qi,
                        y: qj,
                        z: qk,
                    };

                    current_quat.s = qw;

                    let angular_vel =
                        get_angular_velocity_from_quat(previous_quat, current_quat, 0.01);

                    // broadcast the angular velocity
                    writeln!(
                        serial,
                        "ang_vel: x={} y={} z={}",
                        defmt::Display2Format(&format_args!("{:.3}", angular_vel.x)),
                        defmt::Display2Format(&format_args!("{:.3}", angular_vel.y)),
                        defmt::Display2Format(&format_args!("{:.3}", angular_vel.z)),
                    )
                    .unwrap();
                }

                writeln!(
                    serial,
                    "Q: x={} y={} z={} r={}",
                    defmt::Display2Format(&format_args!("{:.3}", qi)),
                    defmt::Display2Format(&format_args!("{:.3}", qj)),
                    defmt::Display2Format(&format_args!("{:.3}", qk)),
                    defmt::Display2Format(&format_args!("{:.3}", qw)),
                )
                .unwrap();

                // update the previous quat with the new readings to prepare for the next loop
                previous_quat.v = Vector3::<f32> {
                    x: qi,
                    y: qj,
                    z: qk,
                };
                previous_quat.s = qw;
                // }
            }

            index += len;
        }

        Timer::after(Duration::from_millis(100)).await;

        count += 1;
    }

    // for inspiration have a look at the examples at https://github.com/esp-rs/esp-hal/tree/esp-hal-v1.2.2/examples
}
