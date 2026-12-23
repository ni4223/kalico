# Spool tag UID to Spoolman on the ACE 2 Pro

The ACE reads its spools' NFC tags, but it never tells the host what a tag's UID is — only the
material, colour and temperatures the tag claims. `[AFC_ACE2_uid]` reads the UID itself through the
reader chip, asks Spoolman which spool that tag is linked to, and sets that spool on the lane. You
get the real spool, with its remaining weight and your own name for it, instead of whatever the tag
was factory-stamped with.

It listens to events `AFC_ACE` sends during an insert and borrows the ACE's reader for a few seconds
per insert. It has no firmware of its own. `AFC_ACE.py` and `AFC_ACE2_uid.py` belong together: take
both from the same version of this branch.

## What you need before anything else

**Read this list first.** Three of these are hard blockers and no amount of configuration gets
around them.

| | |
|---|---|
| **An ACE 2 Pro** | ACE 1 has no build of the patched firmware — its flash is nearly full. |
| **A USB connection to the ACE** | The ACE 2 has no USB socket. It needs Anycubic's own cable rewired to USB-A, so the host talks to the unit directly (it shows up as a CH34x device, `1a86:55d3`). Without this there is no register access and nothing here works. |
| **This Kalico fork** | The hooks live in the AFC that `FlashForge-C5-Modding-Group/kalico` vendors. Upstream AFC-Klipper-Add-On is a different design and does not send these events. |
| **Patched ACE firmware** | `AFC_ACE2PRO.bin` — stock V1.1.31 plus a reader passthrough. Step 1 below. |
| **Spoolman 0.27 or newer** | Older versions have no tag API at all. |

## Setting it up

### 1. Flash the ACE

`AFC_ACE2PRO.bin` is stock ACE 2 Pro firmware V1.1.31 with three extra commands added that pass
reads and writes straight through to the reader chip. It changes nothing else about how the ACE
behaves. Get it from AFC's `firmwares/ACE2/` folder, put it in an `ace_firmware/` folder next to
your `printer.cfg`, then:

```
AFC_ACE_FLASH UNIT=ACE_1 FILE=AFC_ACE2PRO.bin
```

Run it with no `FILE=` first to list what it can see. Power-cycle the ACE when it finishes.

### 2. Check the flash took

Restart and look in the log for the unit's device info:

```
ACE device info: {... 'firmware': 'AFCACE2PRO' ...}
```

`AFCACE2PRO` is the patched build. Stock reports `V1.1.31` and OpenCubic reports `V1.0.0` — on
either of those this module stays silent and sends nothing, which is deliberate: the reader commands
do not exist there and poking at them is not safe.

### 3. Point Moonraker at a Spoolman 0.27+

The lookup is `POST /v1/tag/scan`, Spoolman's own native tag endpoint, made through Moonraker's
Spoolman proxy. Nothing is matched on the printer. Spoolman answers with the linked spool, and this
module sets it.

Older Spoolman answers 404 and the console says `Spoolman has no tag API`. Check with:

```
curl http://<spoolman>:7912/api/v1/info
```

Then **link each spool's tag in Spoolman** — as a native tag, not in `extra`. The UID is uppercase
hex with no separators, which is the same format SpoolPainter and the U1's SpoolLink use. Step 5
below shows you a spool's UID so you can paste it in.

### 4. Turn the factory identify off, and add the module

```ini
[AFC_ACE2 ACE_1]
skip_factory_autostage: True

[AFC_ACE2_uid]
```

Copy `klippy/extras/AFC_ACE2_uid.py` into your Klipper `extras/` folder and **restart the Klipper
service** — not `FIRMWARE_RESTART`, which keeps the old module loaded. On the Creator 5 that is:

```
sh /usr/data/opencreator/startup/commands/restart-klipper.sh
```

> **`skip_factory_autostage: True` is required, and it costs you something.** It is what makes the
> insert's staging feed long enough to turn the spool a full circumference, which is the only way the
> tag reliably passes the reader. It also turns the ACE's own tag identify off **for good**, so
> Spoolman becomes the only source of material, colour and temperatures. A spool whose tag you have
> not linked in Spoolman gets a bare lane — "a spool is here, identity unknown" — rather than the
> factory material. That is the trade: real spools from your own library, or factory guesses.

### 5. Check it reads

With a spool in lane1, turn the spool by hand while this runs:

```
ACE_READ_UID LANE=lane1 APPLY=0 SECONDS=15
```

`APPLY=0` only shows you the UID and changes nothing. If a UID comes back, the cable, firmware and
reader are all good, and the rest is Spoolman. If nothing comes back in 15 seconds of hand-turning,
stop here and fix that before looking at inserts — see Troubleshooting.

Then insert a spool whose tag you have linked. The console should say one line:

```
lane1: tag 53F3DF82520001 = spool 107
```

## When the tag is not read

The lane becomes an **unknown spool**: black, 1000 g, no material, no spool id. It still loads. The
previous spool's data is never kept because a read failed. This goes for an insert during a print too,
where the spool is not turned and the read usually misses. Set the spool by hand, or re-insert it
outside a print.

A tag that was read while Spoolman can't be reached ends the same way, with a warning. There is no
second try when Spoolman is back.

A tag that *was* read but is not linked in Spoolman leaves the lane without a colour or spool id. Link
the tag and re-insert.

With this module in the config and `skip_factory_autostage: True`, AFC no longer takes filament data from
the ACE itself: the ACE keeps the last tag it recognised, which can be an earlier spool's. After a restart
each lane shows what AFC saved for it. `AFC_ACE_RFID_RESCAN` does not work on such a unit; use
`ACE_READ_UID`. A unit on stock ACE firmware keeps the ACE's own tag read.

The console says which it was, in one line:

- `no tag found in 700mm of scanning` — the spool made a full turn past a working reader and nothing
  answered.
- `the tag could not be read, <reason>` — anything else. The spool may well have a tag.

The lane is left as it is when `remember_spool` is on, when you set its spool by hand while the read
was running, and when the ACE does not have the patched firmware.

## Moving a lane while another insert is running

The ACE moves one slot at a time, so while a lane is being staged:

- **Ejecting that lane** stops the staging and then ejects it. The tag is not read and nothing is written
  to the lane.
- **Ejecting or loading** another lane, or loading the one being staged, waits until the staging is done.
- **`LANE_MOVE`**, calibration, the feed test and starting feed assist are refused with a warning.

## Options

```ini
[AFC_ACE2_uid]
#stage_read: True              # read across the insert's staging feed - the read that matters
#stage_parked_seconds: 0.5     # poll before any motion, in case the tag is already on the antenna
#stage_speed: 25               # mm/s for the scan feed
#stage_scan_dist: 700          # mm the scan may feed; under 630 is less than one turn of a full spool
#stage_poll_interval: 0.1      # how often the reader is polled while the scan feeds
#read_on_insert: True          # also try a read after a mid-print insert, at rest
#insert_read_seconds: 4        # keep polling this long after the ACE goes idle
#poll_interval: 0.3            # reader polls for the at-rest read

# Rarely worth changing:
#insert_idle_timeout: 90       # seconds to wait for the ACE to finish its own cycle first
#stage_rate_factor: 0.4        # assumed worst-case fraction of commanded feed speed
#stage_timeout_margin: 20      # seconds of slack on the scan's time bound
#stage_progress_interval: 2.0  # how often the scan checks the slot's fed counter
#reg_timeout: 0.8              # seconds to wait for one reader register command
#firmware_match: AFC           # get_info firmware string that has the reader commands
```

`stage_read` is the one that matters. With it off you only get the at-rest read, which usually misses
— the tag is on a spool that has stopped wherever it stopped.

Lower `stage_poll_interval` reads faster (one run measured 3.4 attempts a second against 2.5), but
0.1 is the rate every successful read so far was measured at, so that is where the default sits.

## Commands and status

```
ACE_READ_UID LANE=<lane> [SECONDS=<0-60>] [APPLY=<0|1>]
```

Reads now. `SECONDS` keeps the reader polling so you can turn the spool by hand until its tag faces
the reader. `APPLY=0` shows the UID without setting anything. The unit has to be idle.

For macros and other tools:

```
printer["AFC_ACE2_uid"].lanes.lane1.uid
printer["AFC_ACE2_uid"].lanes.lane1.spool_id
```

## Troubleshooting

Every message below is on the console, and `AFC.log` always has more. Turn on `[AFC] debug: True`
to see the per-scan numbers (`lane1: read 740mm into the 740mm staging feed [...]`) on the console
as well — that line is in the log either way.

| What you see | What it means |
|---|---|
| Nothing at all, no messages | The firmware is not the patched one, or the module is not loaded. Check for `AFCACE2PRO` in the device info, and that `[AFC_ACE2_uid]` is in a config the printer actually reads. |
| `no tag found in 700mm of scanning` | The spool made a full turn with the reader polling and nothing of ours replied. Usually a spool with no tag, or a tag that is dead or not where the reader can see it. |
| `the tag could not be read, …` | The read did not get far enough to say whether there is a tag. The rows below name the reasons. The lane is an unknown spool: re-insert, or set the spool by hand. |
| `tag <uid> is not linked to a spool in Spoolman` | The read worked. Link that UID to a spool in Spoolman. |
| `tag <uid>, Spoolman has no tag API` | Spoolman is older than 0.27. |
| `tag <uid> was read, but Spoolman can't be reached` | On an insert. The lane becomes an unknown spool: set the spool by hand once Spoolman is back, or re-insert. |
| `tag <uid>, Spoolman not reachable` | The same with `ACE_READ_UID`, which leaves the lane alone. |
| `tag <uid> = spool <n>, but its data could not be fetched` | Spoolman knew the tag, then gave no usable data for the spool. The lane becomes an unknown spool. |
| `tag <uid> is linked to filament <n> in Spoolman` | The tag is linked to a *filament*, not a spool. This module only sets spools. |
| `tag <uid> = spool <n>, but <lane> has it loaded` | Two lanes would end up with the same spool. Nothing is changed; fix it in Spoolman or eject the other lane. |
| `… two tags answered at once` | Both spools on a shared reader replied together and neither can be told apart. |
| `… only lane2's tag answered` | The only tag seen belongs to the spool in the other bay of the pair. |
| `… the reader is busy with another read` | Two inserts overlapped. |
| `… the reader stopped answering …` | The ACE dropped register commands until the module gave the reader up (8 tries per scan) before the spool had made a full turn. |
| `… the scan feed never started` | The ACE took the feed command, or lost it, and nothing moved. AFC then feeds the whole distance itself. |
| `… the scan feed was refused` | The ACE answered the feed command with an error. AFC then feeds the whole distance itself. |
| `… did not become ready` / `… stayed busy` | The ACE was busy the whole time the read could wait. |
| `… the filament reached the head switch first` | The lane was staged again with filament already in the tube. The scan stopped at the switch. |
| `… the ACE did not confirm how far the spool turned` | The slot's distance counter did not answer, or was not this feed's. |
| `… the spool was not moved` | An insert during a print. |
| `… the read failed (…)` | Something else went wrong. The insert carries on; `AFC.log` has the details. |
| Reads only when you turn it by hand, never on insert | `skip_factory_autostage` is probably still `False`, so the staging feed is too short to turn the spool past the reader. |

Each reader serves two bays — lanes 1+2 share one, lanes 3+4 share the other. A tag answering is not
proof of which of the pair it came from, so the module halts tags it has seen on the other bay and
reads again. See the limitations below.

## Known defects and limitations

**The top of `klippy/extras/AFC_ACE2_uid.py` carries the full, current list** — what is broken, what
has never been tested on hardware, and what works but not for the reason it was built. Read it before
trusting a read. The ones worth knowing here:

- **A tag that answers before the spool moves cannot be attributed to a bay, and is applied anyway.**
  On a shared reader this has set two lanes to each other's spools. The neighbour's tag is remembered,
  also across a restart, and is not applied to this lane while the neighbour is loaded. Two cases are
  still open: the neighbour's tag was never read, or the neighbour was ejected and its spool left in
  the bay. Take an ejected spool out before inserting next to it.
- **A spool swapped while the printer is off is not noticed.** The lane shows the previous one until the
  spool is inserted again.
- **Do not send the ACE raw moves (`AFC_ACE_CMD`) while a lane is being staged.** Neither AFC nor the
  module knows about those.
- **Two tags at equal strength are never resolved,** only detected.
- **A spool picked before the insert** (`SET_NEXT_SPOOL_ID`) is replaced by the unknown spool when the
  tag is not read.
- **How it handles a feed that fails has only been tested against a simulated ACE,** not on a printer.

Reads during a print are allowed, for refills. The identify stays off either way, since
`skip_factory_autostage` turned it off permanently.

## If Spoolman can't be reached

This part is in AFC itself and works without the tag read.

- **At startup** each lane keeps the data AFC saved for it. You get one warning that names the lanes, and
  AFC tries again after 10, 30 and 60 seconds, then every minute, without more messages. A lane you
  change or eject in the meantime is left alone.
- **`SET_SPOOL_ID`** changes nothing and says so in one warning. Send it again when Spoolman is back.
- **A tag read on an insert** leaves an unknown spool, with one warning.
- **A spool id Spoolman does not have** gets its own warning at startup, and the lane keeps its data.

## What has been tested

On one Creator 5 with one ACE 2 Pro on the patched firmware:

| | |
|---|---|
| Insert with a linked tag, then eject | works |
| Eject a lane while it is being staged: during the scan, just after the read, during AFC's own feed | the feed stops, one eject, nothing feeds afterwards |
| Eject a lane while another one is being staged | waits, then ejects |
| Restart with Spoolman down, then Spoolman back | lanes keep their data, then update by themselves |
| Tag read while Spoolman is down | unknown spool, one warning, the insert finishes |

Only against a simulated ACE so far: `SET_SPOOL_ID` while Spoolman is down, a load or tool unload while
a lane is being staged, refused lane moves and calibrations, an eject that gives up waiting, and a feed
that fails or loses its reply.

Still to do: the tag of an ejected neighbour whose spool is still in the bay (above), and a lane whose
staging failed part-way being staged again by itself.

## Credits

The reader driver is the UID part of `AFC_rfid_readers.py` and the register link of
`AFC_ACE2_rfid.py` from J0eB0l's AFC-Klipper-Add-On fork (BridgeBox branches, GPLv3). The firmware
patch is J0eB0l's as well, merged into AFC by jimmyjon711. Several constants — the move cap, the
stop-feed retry ladder, the two-clean-frames rule — come from multiACE's `ace_rc522.py` on the same
hardware, and are credited in the code where they are used.
