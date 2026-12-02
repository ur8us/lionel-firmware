#!/usr/bin/env python3
"""Exercise the running panel via PicoProbe. Start on Home with a fixed physical orientation.

Use --elf for the exact installed image and --rotation for the displayed orientation
(0/2 landscape, 1/3 portrait). The test stops at the first incorrect screen. It
only operates navigation controls. The injected reports bypass the touch IC.
"""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile


KEYS = {  # upright landscape and portrait display coordinates
    "mode": ((55, 137), (82, 310)),
    "back": ((55, 137), (82, 25)),
    "cancel": ((55, 32), (82, 25)),
    "audio": ((450, 140), (82, 466)),
    "gain": ((310, 140), (82, 414)),
    "freq": ((185, 42), (82, 85)),
    "more": ((580, 140), (82, 520)),
    "settings": ((210, 40), (82, 90)),
}
SCREENS = {"home": 0, "mode": 1, "more": 2, "audio": 18, "freq": 26, "gain": 12, "settings": 19}

STRESS = """
proc value {address} { lindex [read_memory $address 32 1] 0 }
proc await_value {address expected context} {
    set start [clock milliseconds]
    while {[value $address] != $expected} {
        if {[clock milliseconds] - $start > 300} {
            error "$context: expected $expected, read [value $address] (first attempt failed)"
        }
        sleep 1
    }
}
proc event {key flags} {
    global mailbox xy
    await_value $mailbox 0 "mailbox before $key"
    write_memory $mailbox 32 [list [expr {$flags | $xy($key)}]]
    await_value $mailbox 0 "mailbox after $key"
}
proc tap {key dest duration move} {
    global current screen number maximum
    event $key 0xc0000000
    if {$move} {
        sleep 16
        event $key 0xd0000000
    }
    sleep $duration
    set start [clock milliseconds]
    event $key 0xa8000000
    await_value $current $screen($dest) "$number $key -> $dest"
    set elapsed [expr {[clock milliseconds] - $start}]
    if {$elapsed > $maximum} { set maximum $elapsed }
    incr number
}
set number 0
set maximum 0
await_value $current $screen(home) "initial screen"
set before [list]
foreach address $faults { lappend before [value $address] }
for {set run 0} {$run < $rounds} {incr run} {
    foreach gap {0 10 30 50 70 90 120} {
        tap audio audio 22 0
        tap back home 20 0
        sleep $gap
        tap mode mode 35 0
        tap back home 28 1
        tap more more 24 1
        tap settings settings 23 0
        tap back more 24 0
        tap back home 24 0
        tap freq freq 25 0
        tap cancel home 25 0
        tap gain gain 23 0
        tap back home 20 0
    }
}
sleep 400
await_value $current $screen(home) "after final lift"
set after [list]
foreach address $faults { lappend after [value $address] }
if {$before ne $after} {error "radio/LCD/touch/queue faults changed: $before -> $after"}
echo "PASS $number first-attempt transitions, maximum release-to-visible ${maximum}ms, fault counters $before -> $after"
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path, required=True)
    parser.add_argument("--rotation", required=True, type=int, choices=range(4))
    parser.add_argument("--rounds", type=int, default=2)
    parser.add_argument("--openocd", type=Path)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    bundled = sorted((Path.home() / ".pico-sdk/openocd").glob("*/openocd"))
    executable = args.openocd or (bundled[-1] if bundled else shutil.which("openocd"))
    if not executable:
        parser.error("install OpenOCD with RP2350 support or pass --openocd")
    symbols = {}
    listing = subprocess.check_output(["arm-none-eabi-nm", "-anC", str(args.elf)], text=True)
    for line in listing.splitlines():
        fields = line.split(maxsplit=2)
        if len(fields) == 3:
            symbols[fields[2]] = fields[0]
    fault_names = ("IQ_FAULTS", "LCD_FAULTS", "TOUCH_ERRORS", "TOUCH_DROPPED")
    setup = [
        f"set mailbox 0x{symbols['LIONEL_BENCH_TOUCH']}",
        f"set current 0x{symbols['lionel::PANEL_SCREEN']}",
        "set faults {" + " ".join("0x" + symbols["lionel::" + n] for n in fault_names) + "}",
        f"set rounds {args.rounds}",
    ]
    for name, points in KEYS.items():
        x, y = points[args.rotation % 2]
        x, y = [(x, y), (639 - y, x), (639 - x, 171 - y), (y, 171 - x)][args.rotation]
        setup.append(f"set xy({name}) {(x << 16) | y}")
    for name, number in SCREENS.items():
        setup.append(f"set screen({name}) {number}")
    command = [str(executable)]
    scripts = Path(executable).parent / "scripts"
    if scripts.is_dir():
        command.extend(["-s", str(scripts)])
    with tempfile.TemporaryDirectory() as tmp:
        program = Path(tmp) / "stress.tcl"
        program.write_text("\n".join(setup) + "\n" + STRESS)
        command.extend(["-f", "interface/cmsis-dap.cfg", "-c", "set USE_CORE cm0",
                        "-f", "target/rp2350.cfg", "-c", "adapter speed 3000",
                        "-c", "gdb port disabled; telnet port disabled; tcl port disabled",
                        "-c", "init", "-f", str(program), "-c", "shutdown"])
        subprocess.run(command, check=True)


if __name__ == "__main__":
    main()
