//! Buzzer sound. An active buzzer's internal oscillator sings at about 2.7 kHz while it
//! draws current, so the app plays that tone whenever any buzzer on the bench is
//! energised. Without an audio device (or with CS_NO_AUDIO set) it stays silent.

use raylib::ffi;

pub struct Beeper {
    sound: Option<ffi::Sound>,
}

impl Beeper {
    pub fn new(enabled: bool) -> Self {
        if !enabled || std::env::var_os("CS_NO_AUDIO").is_some() {
            return Self { sound: None };
        }
        unsafe {
            ffi::InitAudioDevice();
            if !ffi::IsAudioDeviceReady() {
                return Self { sound: None };
            }
            // 0.5 s of a 2.7 kHz tone (a whole number of cycles, so restarts are seamless)
            // with the odd harmonics of the buzzer's square drive.
            let rate = 44_100u32;
            let n = rate / 2;
            let mut data: Vec<i16> = (0..n)
                .map(|i| {
                    let t = i as f32 / rate as f32;
                    let w = std::f32::consts::TAU * 2700.0 * t;
                    ((w.sin() + 0.3 * (3.0 * w).sin() + 0.12 * (5.0 * w).sin()) * 0.22 * 32767.0) as i16
                })
                .collect();
            let wave = ffi::Wave { frameCount: n, sampleRate: rate, sampleSize: 16, channels: 1, data: data.as_mut_ptr() as *mut _ };
            let sound = ffi::LoadSoundFromWave(wave);
            Self { sound: Some(sound) }
        }
    }

    /// Call every frame with whether any buzzer is sounding.
    pub fn update(&mut self, on: bool) {
        let Some(s) = self.sound else { return };
        unsafe {
            let playing = ffi::IsSoundPlaying(s);
            if on && !playing {
                ffi::PlaySound(s);
            } else if !on && playing {
                ffi::StopSound(s);
            }
        }
    }
}
