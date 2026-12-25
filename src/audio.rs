//! Sound card output. The simulator thread fills a queue; the callback empties it. The
//! fill level of the queue is the clock of the simulator. (Stream set-up from TractionSim.)

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

#[derive(Default)]
pub struct Queue {
    pub samples: Mutex<VecDeque<f32>>,
    /// Frames that the sound card has taken.
    pub taken: AtomicU64,
}

pub struct Output {
    /// Kept alive: dropping the stream stops the sound.
    _stream: cpal::Stream,
    pub rate: u32,
}

impl Output {
    pub fn start(queue: Arc<Queue>) -> Result<Self, String> {
        let device = cpal::default_host().default_output_device().ok_or("no sound output device")?;
        let config = device.default_output_config().map_err(|e| e.to_string())?;
        let (rate, channels, format) = (config.sample_rate(), config.channels() as usize, config.sample_format());
        let config: cpal::StreamConfig = config.into();
        let err = |e| eprintln!("audio output: {e}");
        let stream = match format {
            cpal::SampleFormat::F32 => device.build_output_stream(config, callback::<f32>(queue, channels), err, None),
            cpal::SampleFormat::I16 => device.build_output_stream(config, callback::<i16>(queue, channels), err, None),
            cpal::SampleFormat::U16 => device.build_output_stream(config, callback::<u16>(queue, channels), err, None),
            f => return Err(format!("sound device format {f} is not handled")),
        }
        .map_err(|e| e.to_string())?;
        stream.play().map_err(|e| e.to_string())?;
        Ok(Self { _stream: stream, rate })
    }
}

fn callback<T>(queue: Arc<Queue>, channels: usize) -> impl FnMut(&mut [T], &cpal::OutputCallbackInfo) + Send + 'static
where
    T: cpal::SizedSample + cpal::FromSample<f32>,
{
    let mut last = 0f32;
    move |data: &mut [T], _| {
        let mut q = queue.samples.lock().unwrap();
        for f in data.chunks_mut(channels.max(1)) {
            // An empty queue fades out with no click.
            last = q.pop_front().unwrap_or(last * 0.995);
            let n = f.len().min(2);
            f[..n].fill(T::from_sample(last));
            f[n..].fill(T::from_sample(0.0));
        }
        queue.taken.fetch_add((data.len() / channels.max(1)) as u64, Ordering::Relaxed);
    }
}
