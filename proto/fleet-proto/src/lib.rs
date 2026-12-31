pub mod fleet {
    pub mod v1 {
        include!(concat!(env!("OUT_DIR"), "/fleet.v1.rs"));
    }
}

pub use fleet::v1::*;
