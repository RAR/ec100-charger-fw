# Modbus RTU server

The Modbus RTU server on the RS485 jack, and the `oem_modbus.py` client. Back to the [README](../README.md).

## Modbus

The `charger` app runs a Modbus RTU server on the rear RJ45 RS485 jack (J5), the same jack the bootloader uses. The line is
9600 8N1 with address 1 (both are settings, HR 7 and 8). From a Mac, use an FTDI USB-RS485 adapter. `oem_modbus.py` opens the
port with RTS and DTR off.

```bash
T="--port /dev/cu.usbserial-XXXX"
.venv/bin/python tools/oem_modbus.py $T status --watch 2    # decoded IR 0-39
.venv/bin/python tools/oem_modbus.py $T get 0 1 4 5          # holding registers
.venv/bin/python tools/oem_modbus.py $T set 0=20             # max current, A
.venv/bin/python tools/oem_modbus.py $T set 1=5700 5=5700    # Charge V and Stop V, checked together
.venv/bin/python tools/oem_modbus.py $T pause on             # also: charge-now, clear-fault, relay on|off
```

The register map (input registers, settings HR 0-17, and the runtime registers at HR 100-120) is in
[spec §4](history/superpowers/specs/2026-10-14-oem-board-firmware-design.md). Values are raw integers, so Charge V is volts × 100.
`not available` values (0xFFFF unsigned, 0x7FFF signed) print as `n/a`. An exception reply prints its name and exits 1; no
reply exits 2. Exception 06 means the menu is open on the panel.

A write that breaks a clamp is refused with exception 03 and nothing is stored. A `set` of settings only (HR 0-17) first
reads HR 0-16 (and HR 17 if it is being set), then writes the span from the lowest to the highest given register as one FC 16. The firmware checks
the result as a whole, so the order of the values doesn't matter: `set 1=5700 5=5700` works from the defaults, although
Charge V alone below Stop V would be refused. Other registers are written one run of consecutive registers at a time;
if a later write fails, the tool prints the registers it had already applied.

**Relay mode 2 (Modbus, HR 10).** The contact follows HR 112, also through a fault (Auto opens it on a fault; Modbus
leaves that to the master, so a generator can warm up and cool down unloaded). Charging doesn't depend on it.

**Relay watchdog (HR 17, firmware 3.14).** By default (HR 17 = 0) the contact stays as the master last set it, even if
the master goes away. Set HR 17 to a time in seconds (up to 3600) and the master has to keep saying ON:
- Each write of 1 to HR 112 starts the time again. Nothing else does: not polling, not the HR 100 heartbeat, not other
  writes. A write of 0 opens the contact at once.
- When the time runs out, HR 112 itself goes back to 0 and the contact opens. Only a new write of 1 closes it again,
  so a link that comes back or a mode change doesn't restart the generator.
- IR 19 is the time left in seconds (0 with the command off, 0xFFFF with the watchdog off). IR 4 bit 9 is set once the
  watchdog has opened the contact, until the next write to HR 112.
- HR 17 is stored with the settings; HR 112 is 0 after any restart. Lowering HR 17 below the time already gone opens
  the contact at once.
- For example `oem_modbus.py ... set 17=60`, then `relay on` at least every 60 s (every 10 to 20 s leaves room for a
  lost write).

The watchdog covers the master and the link. If the charger's own firmware hangs, its hardware watchdog restarts it,
and the contact is open after a restart.

Input register 18 is reserved and reads 0 (the spec's "source age" was never implemented). IR 4 bit 2 says whether the
configured source is stale, and E15 in IR 3 shows the fallback.

**Diagnostic override (HR 130-133).** For bench work on the modules themselves: `oem_modbus.py ... diag 53.2 0 psu1 60`
holds PSU1 out of standby at 53.20 V and 0 A for 60 s (PSU2 stands by), whatever the session or pause says. The current
(HR 132) is per module, and the total can't exceed Max current: with both modules (`both`, mask 3) each may ask at most half
of it, and a later lower Max current caps it again. The voltage can't exceed Charge V. `diag off`, any pause command, a
fault, a BMS alarm or stop, a high cell, E17, the Up + Down restart or the timeout ends it.

**Module temperatures and fans (firmware 3.15).** Each module's block (IR 20-29 and 30-39) carries its inlet
temperature (+4), heatsink temperature (+5) and two fan speeds in rpm (+6, +7), read from the module about once a
second; `status` prints them. The fans are the module's own business: they stop in standby and speed up with load, and
no command for them is known. A fan fault is alarm bit 4, which stops charging with **E4**. Before 3.15 the inlet
temperature and fan speeds read not available. Temperatures below 0 °C are decoded as signed since 3.15; how the modules
encode them has not been seen on a real module yet, so treat a sub-zero reading with care.

**CAN probe (HR 134, firmware 3.15).** For a module that stays offline. The firmware only talks to module addresses 1
and 2, so a module that came up on another address looks the same as a dead one. `oem_modbus.py ... can-probe` sends one
read of the slot ID to address 0, which modules answer whatever their address, waits 1.5 s and prints who replied (IR
43-49), along with the CAN controller's error state and counters (IR 40-42). It only reads, so it is safe while charging.
A healthy charger shows two replies, with slot IDs `01 01` and `01 02`. One reply means the other module isn't
answering on CAN at all (no power, or a fault in the module or its slot). Two replies with PSU2 still offline mean the
module is alive but not on address 2.

A pause (HR 110 or the panel) survives a watchdog reset and a reboot by HR 120 (including `--modbus-reboot`), but not a
power-cycle.

The module fallback settings (HR 15 and 16) are sent to the modules at boot, so a change takes effect after the next reboot
(for example HR 120 = 0xB007). After a reboot keep the line quiet for ~3 s: the stock bootloader only starts the app
after 1.5 s without RS485 traffic, so polling faster keeps the board in the bootloader.

**Update without a power-cycle.** `oem_update.py --modbus-reboot` (with `--modbus-baud 9600` and `--modbus-addr 1` as defaults)
first writes HR 120 = 0xB007 at the Modbus settings, then runs the usual handshake at 460800 baud. Since 3.12 the board
first puts both modules in standby and resets about a second after the reply (at most 3 s); the bootloader window is
only 1.5 s, so the handshake starts right after the reply and keeps trying. If the board doesn't answer (it may be running stock), the tool warns
and carries on, and you power-cycle as before. If the board acked but the bootloader hasn't answered within about 5 s,
the tool says so: power-cycle the board then, while it keeps waiting. `oem_modbus.py reboot-bootloader` sends the same
request on its own.
