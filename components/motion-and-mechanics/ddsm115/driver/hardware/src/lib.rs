#![no_std]

extern crate alloc;

use alloc::string::String;
use core::{f64::consts::TAU, time::Duration};
use phoxal::{
    api::{Angle, AngularVelocity, Error},
    capabilities::rotation::EncoderState,
    hardware::{Ddsm115Drive, Grants, Provider, SerialFeedback, SerialSample},
    physical::{Measurement, Validity},
};
use phoxal_ddsm115::{Ports, update};

const POLL_PERIOD_NS: u64 = 5_000_000;
const ENCODER_FRESHNESS_NS: u64 = 30_000_000;
const RADIANS_PER_SECOND_PER_RPM: f64 = TAU / 60.;
const VELOCITY_MODE: u8 = 2;
const UNAVAILABLE: Measurement<EncoderState> = Measurement {
    value: None,
    sampled_at_ns: 0,
    valid_until_ns: 0,
    validity: Validity::Unavailable,
};

pub struct Hardware {
    ports: Ports,
    drive: Ddsm115Drive,
    encoder: Measurement<EncoderState>,
    pending_encoder: Option<Measurement<EncoderState>>,
    last_demand: Option<(i16, Duration)>,
}

impl Provider for Hardware {
    type Ports = Ports;
    type Settings = ();
    type Resources = Ddsm115Drive;

    const PERIOD_NS: Option<u64> = Some(POLL_PERIOD_NS);

    fn bind_resources(grants: &mut impl Grants) -> Result<Self::Resources, String> {
        let drive = grants.ddsm115_drive("serial")?;
        if drive.minimum_validity() >= Duration::from_nanos(ENCODER_FRESHNESS_NS - POLL_PERIOD_NS) {
            return Err("The RS485 timing budget leaves no usable DDSM115 command window within the 30 ms encoder lifetime. Review the measured Host reply timeout.".into());
        }
        Ok(drive)
    }

    fn new(ports: Ports, drive: Ddsm115Drive, _: ()) -> Result<Self, Error> {
        Ok(Self {
            ports,
            drive,
            encoder: UNAVAILABLE,
            pending_encoder: None,
            last_demand: None,
        })
    }

    fn tick(&mut self, now: Duration) -> Result<(), Error> {
        // The Host stamps serial requests on its wall clock. A callback can run
        // late while still carrying the earlier logical boundary.
        if let Some(sample) = self
            .pending_encoder
            .take_if(|sample| sampled_by(*sample, now))
        {
            self.encoder = sample;
        }
        if let Some(sample) = self.drive.poll()?
            && sample.kind == SerialFeedback::Status
        {
            let sample = decode_status(&sample)?;
            if sampled_by(sample, now) {
                self.encoder = sample;
            } else {
                self.pending_encoder = Some(sample);
            }
        }
        let encoder = self.encoder;
        let fresh = now < Duration::from_nanos(encoder.valid_until_ns);
        update(
            &mut self.ports,
            if fresh { encoder } else { UNAVAILABLE },
            |request| apply(&mut self.drive, &mut self.last_demand, now, request),
        )
    }
}

fn sampled_by(sample: Measurement<EncoderState>, now: Duration) -> bool {
    Duration::from_nanos(sample.sampled_at_ns) <= now
}

fn decode_status(sample: &SerialSample) -> Result<Measurement<EncoderState>, Error> {
    let bytes: &[u8; 10] = sample
        .bytes
        .as_slice()
        .try_into()
        .map_err(|_| Error::InvalidFrame)?;
    if bytes[8] != 0 {
        return Err(Error::Faulted);
    }
    if bytes[1] != VELOCITY_MODE {
        return Err(Error::Authority);
    }
    let sampled_at_ns =
        u64::try_from(sample.requested_at.as_nanos()).map_err(|_| Error::OutOfRange)?;
    let valid_until_ns = sampled_at_ns
        .checked_add(ENCODER_FRESHNESS_NS)
        .ok_or(Error::OutOfRange)?;
    let rpm = i16::from_be_bytes([bytes[4], bytes[5]]);
    Ok(Measurement {
        value: Some(EncoderState {
            position: Angle(f64::from(bytes[7]) / 255. * TAU),
            velocity: AngularVelocity(f64::from(rpm) * RADIANS_PER_SECOND_PER_RPM),
        }),
        sampled_at_ns,
        valid_until_ns,
        validity: Validity::Fresh,
    })
}

fn apply(
    drive: &mut Ddsm115Drive,
    last_demand: &mut Option<(i16, Duration)>,
    now: Duration,
    request: Option<(AngularVelocity, Duration)>,
) -> Result<(), Error> {
    let (rpm, deadline) = match request {
        Some((velocity, deadline)) => {
            let rpm = velocity.0 / RADIANS_PER_SECOND_PER_RPM;
            // Round to the nearest signed whole RPM within the shared Driver's speed limit.
            ((rpm + rpm.signum() * 0.5) as i16, deadline)
        }
        None => (0, now),
    };
    if rpm == 0 {
        if last_demand.take().is_some() {
            drive.set_rpm_until(0, now)?;
        }
        return Ok(());
    }
    if *last_demand != Some((rpm, deadline)) {
        match drive.set_rpm_until(rpm, deadline) {
            Ok(()) => *last_demand = Some((rpm, deadline)),
            Err(Error::Expired)
                if last_demand
                    .is_some_and(|(previous, until)| previous != rpm || until > deadline) =>
            {
                drive.set_rpm_until(0, now)?;
                *last_demand = None;
            }
            Err(Error::Expired) => {}
            Err(error) => return Err(error),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::rc::Rc;
    use core::cell::RefCell;
    use phoxal::hardware::SerialQuery;

    #[test]
    fn status_preserves_signed_velocity_and_request_deadline() {
        let [speed_high, speed_low] = (-60_i16).to_be_bytes();
        let mut sample = SerialSample {
            requested_at: Duration::from_millis(17),
            kind: SerialFeedback::Status,
            bytes: alloc::vec![1, 2, 0, 0, speed_high, speed_low, 0, 64, 0, 0],
        };
        let measurement = decode_status(&sample).unwrap();
        let state = measurement.value.unwrap();
        assert_eq!(state.position, Angle(64. / 255. * TAU));
        assert!((state.velocity.0 + TAU).abs() < 1e-12);
        assert_eq!(measurement.sampled_at_ns, 17_000_000);
        assert_eq!(measurement.valid_until_ns, 47_000_000);
        sample.bytes[8] = 1;
        assert_eq!(decode_status(&sample), Err(Error::Faulted));
        sample.bytes[8] = 0;
        sample.bytes[1] = 3;
        assert_eq!(decode_status(&sample), Err(Error::Authority));
    }

    #[test]
    fn a_rejected_shorter_deadline_brakes_the_previous_demand() {
        let writes = Rc::new(RefCell::new(alloc::vec::Vec::new()));
        let log = Rc::clone(&writes);
        let mut drive = Ddsm115Drive::bind(
            SerialQuery::bind(|| Ok(None)),
            Duration::from_millis(18),
            move |rpm, deadline| {
                log.borrow_mut().push((rpm, deadline));
                if rpm == 0 {
                    Ok(())
                } else {
                    Err(Error::Expired)
                }
            },
        );
        let now = Duration::from_millis(15);
        let deadline = Duration::from_millis(20);
        let mut last_demand = Some((40, Duration::from_millis(30)));
        let velocity = AngularVelocity(40. * RADIANS_PER_SECOND_PER_RPM);
        apply(
            &mut drive,
            &mut last_demand,
            now,
            Some((velocity, deadline)),
        )
        .unwrap();
        assert_eq!(&*writes.borrow(), &[(40, deadline), (0, now)]);
        assert_eq!(last_demand, None);
    }
}
