use std::fs;
use std::io;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone)]
pub struct GyroSensor {
    pub path: PathBuf,
    scale: f64,
    offset: f64,

    // Filtering state
    bias_x: f64,
    bias_y: f64,
    bias_z: f64,

    smooth_x: f64,
    smooth_y: f64,
    smooth_z: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct AngularVelocity {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl GyroSensor {
    pub fn detect() -> io::Result<Vec<GyroSensor>> {
        let mut sensors = Vec::new();

        for entry in fs::read_dir("/sys/bus/iio/devices/")? {
            let entry = entry?;
            let path = entry.path();

            if !path.is_dir() {
                continue;
            }

            let name_path = path.join("name");
            if !name_path.exists() {
                continue;
            }

            let name = fs::read_to_string(&name_path)?.trim().to_string();
            if name != "gyro_3d" {
                continue;
            }

            let scale = read_f64(&path.join("in_anglvel_scale"))?;
            let offset = read_f64(&path.join("in_anglvel_offset"))?;

            sensors.push(GyroSensor {
                path,
                scale,
                offset,
                bias_x: 0.0,
                bias_y: 0.0,
                bias_z: 0.0,
                smooth_x: 0.0,
                smooth_y: 0.0,
                smooth_z: 0.0,
            });
        }

        sensors.sort_by_key(|s| extract_device_number(&s.path));
        Ok(sensors)
    }

    pub fn read_filtered(&mut self) -> io::Result<AngularVelocity> {
        let x_raw = read_f64(&self.path.join("in_anglvel_x_raw"))?;
        let y_raw = read_f64(&self.path.join("in_anglvel_y_raw"))?;
        let z_raw = read_f64(&self.path.join("in_anglvel_z_raw"))?;

        let mut x = (x_raw + self.offset) * self.scale;
        let mut y = (y_raw + self.offset) * self.scale;
        let mut z = (z_raw + self.offset) * self.scale;

        // --- 1. Bias estimation (slow drift correction) ---
        let bias_alpha = 0.0005; // slow learning rate
        self.bias_x = self.bias_x * (1.0 - bias_alpha) + x * bias_alpha;
        self.bias_y = self.bias_y * (1.0 - bias_alpha) + y * bias_alpha;
        self.bias_z = self.bias_z * (1.0 - bias_alpha) + z * bias_alpha;

        x -= self.bias_x;
        y -= self.bias_y;
        z -= self.bias_z;

        // --- 2. Deadband (ignore tiny noise) ---
        let deadband = 0.0008;
        if x.abs() < deadband { x = 0.0; }
        if y.abs() < deadband { y = 0.0; }
        if z.abs() < deadband { z = 0.0; }

        // --- 3. Exponential smoothing ---
        let alpha = 0.2; // smoothing factor
        self.smooth_x = self.smooth_x * (1.0 - alpha) + x * alpha;
        self.smooth_y = self.smooth_y * (1.0 - alpha) + y * alpha;
        self.smooth_z = self.smooth_z * (1.0 - alpha) + z * alpha;

        Ok(AngularVelocity {
            x: self.smooth_x,
            y: self.smooth_y,
            z: self.smooth_z,
        })
    }
}

fn read_f64(path: &Path) -> io::Result<f64> {
    let s = fs::read_to_string(path)?;
    Ok(s.trim().parse::<f64>().unwrap_or(0.0))
}

fn extract_device_number(path: &Path) -> u32 {
    path.file_name()
        .and_then(|n| n.to_str())
        .and_then(|n| n.strip_prefix("iio:device"))
        .and_then(|n| n.parse::<u32>().ok())
        .unwrap_or(u32::MAX)
}
