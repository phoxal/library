#![no_std]

use phoxal::capabilities::vacuum::VacuumServer;

#[phoxal::ports]
pub struct Ports {
    pub vacuum: VacuumServer,
}
