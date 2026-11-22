# Imported Astra918 baseline

The firmware and host directories were copied from `astra918sdr` revision
`e5a57c6567c7bafc61432833f06eb6ac8157a14e`. The original MIT licence is in
`LICENSE`.

The `astra918` binary retains Astra's USB I/Q and transmitter interfaces. The
separate `lionel` binary is the receiver-only implementation under development.
The latter has not been tested on the assembled board. See `PLAN.md` for the
remaining integration, performance and validation work.
