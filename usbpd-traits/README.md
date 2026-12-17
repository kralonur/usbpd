# Traits for the USB PD library

Modeled after the [USB Power Delivery Specification, Release 3.3, Version 1.0 (October 2026)](https://usb.org/document-library/usb-power-delivery).

Defines traits that are required by the main [usbpd](https://crates.io/crates/usbpd) library crate
- `Driver` provides methods to talk to a device's PHY
