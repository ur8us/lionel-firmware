//! Byte-stream CAT simulator using the production parser and receiver model.
use astra918_firmware::lionel::{Mode, Receiver};
use astra918_firmware::lionel_cat::{self, Parser};
use std::io::{self, Read, Write};

fn main() -> io::Result<()> {
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let mut parser = Parser::default();
    let mut receiver = Receiver::default();
    let mut last_fm = Mode::Nfm;
    let mut byte = [0_u8; 1];
    while input.read(&mut byte)? != 0 {
        if let Some(command) = parser.push(byte[0]) {
            let response = match command {
                Ok(command) => {
                    if let Some(next) = lionel_cat::candidate(receiver.applied(), command, last_fm)
                    {
                        if !receiver.prepare(next) {
                            output.write_all(b"?;")?;
                            output.flush()?;
                            continue;
                        }
                        receiver.finish(true);
                        if matches!(next.mode, Mode::Nfm | Mode::Wfm) {
                            last_fm = next.mode;
                        }
                    }
                    lionel_cat::reply(receiver.applied(), command)
                }
                Err(()) => {
                    output.write_all(b"?;")?;
                    output.flush()?;
                    continue;
                }
            };
            output.write_all(response.as_bytes())?;
            output.flush()?;
        }
    }
    Ok(())
}
