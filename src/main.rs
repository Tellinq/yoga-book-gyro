mod gyro;
use gyro::*;

fn main() -> std::io::Result<()> {
    let mut















    sensors = GyroSensor::detect()?;

    if sensors.is_empty() {
        eprintln!("No gyro_3d sensors found");
        return Ok(());
    }

    println!("Detected {} gyro sensors:", sensors.len());
    for s in &sensors {
        println!("  {:?}", s.path);
    }

    // Read first gyro
    // let gyro = &sensors[1];
    let mut gyro = sensors.remove(0);

    loop {
        let ang = gyro.read_filtered()?;
        println!("ω = x:{:.4} y:{:.4} z:{:.4} rad/s", ang.x, ang.y, ang.z);
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
}
