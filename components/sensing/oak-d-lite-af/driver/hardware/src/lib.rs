//! Run the OAK-D Lite capture outside the supervision callback and publish only fresh frames.
use std::{
    fs::File,
    os::{fd::IntoRawFd, unix::fs::FileExt},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, SyncSender, TryRecvError},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use phoxal::{
    api::Error,
    hardware::{Grants, Provider, UsbDevice},
    physical::{CameraFrame, CameraPixels, MAX_NATIVE_CAMERA_PIXELS, Measurement, Validity},
};
use phoxal_oak_d_lite::Ports;

const FRESHNESS: Duration = Duration::from_millis(102);
const ATTACHMENT_LIMIT: Duration = Duration::from_secs(8);
const USB_VENDOR: u16 = 0x03e7;
const BOOT_PRODUCT: u16 = 0x2485;
const OPERATING_PRODUCT: u16 = 0xf63b;

pub struct Hardware {
    ports: Ports,
    usb: UsbDevice,
    worker: Option<Worker>,
}

impl Provider for Hardware {
    type Ports = Ports;
    type Settings = ();
    type Resources = UsbDevice;

    const PERIOD_NS: Option<u64> = Some(10_000_000);

    fn bind_resources(grants: &mut impl Grants) -> Result<Self::Resources, String> {
        grants.usb_device("capture")
    }

    fn new(ports: Ports, usb: UsbDevice, _: ()) -> Result<Self, Error> {
        Ok(Self {
            ports,
            usb,
            worker: None,
        })
    }

    fn tick(&mut self, now: Duration) -> Result<(), Error> {
        if self.worker.is_none() {
            self.worker = Some(Worker::start()?);
        }
        let worker = self.worker.as_mut().ok_or(Error::Faulted)?;
        let [rgb, depth] = worker.poll(&mut self.usb)?;
        if let Some(measurement) = rgb.and_then(|sample| sample.measurement(now)) {
            self.ports.rgb.frame.publish_measurement(measurement)?;
        }
        if let Some(measurement) = depth.and_then(|sample| sample.measurement(now)) {
            self.ports.depth.frame.publish_measurement(measurement)?;
        }
        Ok(())
    }
}

struct Sample {
    frame: CameraFrame,
    received_at: Instant,
    capture_age: Duration,
}

impl Sample {
    fn measurement(self, now: Duration) -> Option<Measurement<CameraFrame>> {
        let age = self.capture_age.checked_add(self.received_at.elapsed())?;
        if age >= FRESHNESS {
            return None;
        }
        let sampled_at = now.checked_sub(age)?;
        Some(Measurement {
            value: Some(self.frame),
            sampled_at_ns: sampled_at.as_nanos().try_into().ok()?,
            valid_until_ns: sampled_at
                .checked_add(FRESHNESS)?
                .as_nanos()
                .try_into()
                .ok()?,
            validity: Validity::Fresh,
        })
    }
}

struct UsbRequest {
    operating: bool,
    response: SyncSender<File>,
}

#[derive(Default)]
struct Shared {
    frames: Mutex<[Option<Sample>; 2]>,
    cancelled: AtomicBool,
}

struct Worker {
    requests: Receiver<UsbRequest>,
    pending: Option<UsbRequest>,
    shared: Arc<Shared>,
    task: JoinHandle<i32>,
}

impl Worker {
    fn start() -> Result<Self, Error> {
        let (sender, requests) = mpsc::sync_channel(1);
        let shared = Arc::new(Shared::default());
        let worker_state = CallbackState {
            requests: sender,
            shared: Arc::clone(&shared),
        };
        let task = thread::Builder::new()
            .name("oak-capture".into())
            .spawn(move || worker_state.run())
            .map_err(|_| Error::Faulted)?;
        Ok(Self {
            requests,
            pending: None,
            shared,
            task,
        })
    }

    fn poll(&mut self, usb: &mut UsbDevice) -> Result<[Option<Sample>; 2], Error> {
        if self.task.is_finished() {
            return Err(Error::Faulted);
        }
        if self.pending.is_none() {
            match self.requests.try_recv() {
                Ok(request) => self.pending = Some(request),
                Err(TryRecvError::Empty) => (),
                Err(TryRecvError::Disconnected) => return Err(Error::Faulted),
            }
        }
        if let Some(request) = self.pending.take() {
            let attachment = usb.open().and_then(|descriptor| {
                let file = File::from(descriptor);
                Ok((identity(&file)?, file))
            });
            match attachment {
                Ok((identity, file)) => {
                    if request.operating && identity == (USB_VENDOR, BOOT_PRODUCT) {
                        self.pending = Some(request);
                    } else {
                        let expected = if request.operating {
                            OPERATING_PRODUCT
                        } else {
                            BOOT_PRODUCT
                        };
                        if identity != (USB_VENDOR, expected) {
                            return Err(Error::InvalidMetadata);
                        }
                        request
                            .response
                            .try_send(file)
                            .map_err(|_| Error::Faulted)?;
                    }
                }
                Err(Error::Unavailable) => self.pending = Some(request),
                Err(error) => return Err(error),
            }
        }
        let mut frames = self.shared.frames.lock().map_err(|_| Error::Faulted)?;
        Ok([frames[0].take(), frames[1].take()])
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        // The worker never owns a grant. Dropping its response sender wakes a
        // pending open, and the Development Host owns the application's hard stop.
        self.shared.cancelled.store(true, Ordering::Release);
    }
}

fn identity(file: &File) -> Result<(u16, u16), Error> {
    let mut descriptor = [0; 18];
    file.read_exact_at(&mut descriptor, 0)
        .map_err(|_| Error::Unavailable)?;
    if descriptor[0] != 18 || descriptor[1] != 1 {
        return Err(Error::InvalidMetadata);
    }
    Ok((
        u16::from_le_bytes([descriptor[8], descriptor[9]]),
        u16::from_le_bytes([descriptor[10], descriptor[11]]),
    ))
}

struct CallbackState {
    requests: SyncSender<UsbRequest>,
    shared: Arc<Shared>,
}

impl CallbackState {
    fn run(self) -> i32 {
        let callbacks = Callbacks {
            open,
            keep_running,
            frame,
        };
        // Stream only calls back on this worker. Neither pointer escapes the call.
        unsafe { phoxal_oak_stream(&callbacks, &self) }
    }
}

#[repr(C)]
struct Callbacks {
    open: unsafe extern "C" fn(*const CallbackState, bool) -> i32,
    keep_running: unsafe extern "C" fn(*const CallbackState) -> bool,
    frame: unsafe extern "C" fn(
        *const CallbackState,
        bool,
        u16,
        u16,
        *const [f64; 4],
        *const u8,
        usize,
        u64,
    ) -> bool,
}

unsafe extern "C" {
    fn phoxal_oak_stream(callbacks: *const Callbacks, state: *const CallbackState) -> i32;
}

unsafe extern "C" fn open(state: *const CallbackState, operating: bool) -> i32 {
    // The C++ worker's synchronous call holds the callback state alive.
    let state = unsafe { &*state };
    let (response, receive) = mpsc::sync_channel(1);
    if state
        .requests
        .try_send(UsbRequest {
            operating,
            response,
        })
        .is_err()
    {
        return -1;
    }
    receive
        .recv_timeout(ATTACHMENT_LIMIT)
        .map_or(-1, File::into_raw_fd)
}

unsafe extern "C" fn keep_running(state: *const CallbackState) -> bool {
    // The C++ worker's synchronous call holds the callback state alive.
    !unsafe { &*state }.shared.cancelled.load(Ordering::Acquire)
}

unsafe extern "C" fn frame(
    state: *const CallbackState,
    rgb: bool,
    width: u16,
    height: u16,
    intrinsics: *const [f64; 4],
    pixels: *const u8,
    bytes: usize,
    capture_age_ns: u64,
) -> bool {
    let received_at = Instant::now();
    let count = usize::from(width) * usize::from(height);
    if !(1..=MAX_NATIVE_CAMERA_PIXELS).contains(&count)
        || bytes != count * if rgb { 3 } else { 2 }
        || pixels.is_null()
        || intrinsics.is_null()
    {
        return false;
    }
    // The stream frame owns these buffers for the duration of this call.
    let (state, intrinsics, pixels) = unsafe {
        (
            &*state,
            *intrinsics,
            std::slice::from_raw_parts(pixels, bytes),
        )
    };
    let pixels = if rgb {
        CameraPixels::Rgb(
            pixels
                .chunks_exact(3)
                .map(|p| [p[0], p[1], p[2]])
                .collect::<Vec<_>>()
                .into(),
        )
    } else {
        CameraPixels::Depth(
            pixels
                .chunks_exact(2)
                .map(|p| u16::from_le_bytes([p[0], p[1]]))
                .collect::<Vec<_>>()
                .into(),
        )
    };
    let sample = Sample {
        frame: CameraFrame {
            width,
            height,
            intrinsics,
            pixels,
        },
        received_at,
        capture_age: Duration::from_nanos(capture_age_ns),
    };
    let Ok(mut frames) = state.shared.frames.lock() else {
        return false;
    };
    frames[usize::from(!rgb)] = Some(sample);
    true
}
