# tops-aqm

Queue management for the flows that the PPE offloads on the MediaTek MT7988 (Banana Pi BPI-R4 and R4 Pro), which runs
on the five Xtensa cores of the TOPS NPU. Once the PPE has an entry for a flow its frames never reach the kernel, so
fq_codel or cake on the host never see them. The kernel steers these entries to TOPS instead (TPORT 5) and tops-aqm
queues the frames there, before QDMA sends them to their port.

Upload means frames to the WAN port and download all the others. Each direction gets:
- fq_codel style flow queueing with CoDel per flow (RFC 8289) and ECN marking.
- L4S (RFC 9331): ECT(1) frames are marked CE above a 1 ms step and CoDel never drops them.
- Per-device fairness, i.e. a round robin over the LAN hosts before the round robin over their flows.
- A conservative ACK filter, where a newer pure ACK replaces an older one at the tail of the same flow.
- Pacing just under the line rate, so the queue builds here and not in QDMA or at the ISP.
- Longest-queue drop when the buffer is full.

There are no rate limits per device or class, no tunnels and no telemetry beyond counters.

## Requirements

You need an MT7988 board with the mtk-npu driver of
[meehien/linux-bpi](https://github.com/meehien/linux-bpi), where issue #68 powers the cluster and loads
the images. #74 runs tops-aqm as a service (start at boot, heartbeat, restart after a hang) and steers the offloaded
flows to it. #78 gives it two DRAM chunks of 4 MiB for the frames, and without it the frames stay in the 1 MiB
packet SRAM.

The build needs the xtensa-dc233c toolchain of the [Zephyr SDK](https://github.com/zephyrproject-rtos/sdk-ng), GNU
make and python3. I tested it with SDK 0.17.0 (gcc 12.2), where only the toolchain archive of about 45 MB is needed
and not the whole SDK. The unit tests need a host gcc. Because the code is built for the call0 ABI it does not use
register windows. `start.S` sets up the processor state and the stack, as the C code runs on a TOPS core with no
runtime under it.

## Build

    make CROSS=/path/to/xtensa-dc233c_zephyr-elf/bin/xtensa-dc233c_zephyr-elf- VER=aqm-9
    make -C test

The first command gives `tops-aqm-offload.img` for cores 0-3 and `tops-aqm-mgmt.img` for the management core, in
MediaTek's NPU image format as `scripts/npu-fw-pack.py` writes it. The header time comes from SOURCE_DATE_EPOCH when
it is set, which makes two builds of the same tree give the same images. The second command builds `aqm.c`, `sta.c`
and `parse.h` for the host. It then runs the checks over both buffer layouts, one in the packet SRAM and one in DRAM.

## Install

Copy both images to `/usr/lib/firmware/mediatek` and give mtk-npu its options, for example in
`/etc/modprobe.d/tops-aqm.conf`:

    options mtk-npu aqm=1 fw_mgmt=mediatek/tops-aqm-mgmt.img fw_offload=mediatek/tops-aqm-offload.img aqm_wan_port=2 aqm_rate_up=950000 aqm_rate_down=950000

`aqm_wan_port` is the PSE port of the WAN GDM (1 for GDM1, 2 for GDM2, 15 for GDM3). The rates are in kbps. They
should be just under what the line really gives, as otherwise the queue builds upstream and the AQM has nothing to
manage. `aqm_ports` limits the steering to a mask of PSE ports. `modinfo mtk-npu` lists the rest: CoDel target and
interval, L4S step, feature bits, cap, `aqm_dram` and `aqm_sta_us`.

## Design

### Cores

| core | role |
|---|---|
| offload 0 | TDMA RX rings 0 and 1: parse, classify, hand the frame to a scheduler |
| offload 1 | TDMA RX rings 2 and 3, the same |
| offload 2 | upload scheduler (frames whose final port is the WAN port) |
| offload 3 | download scheduler (all other steered frames) |
| mgmt | host commands, TDMA set-up and stop, the only writer of the TX ring, returns sent buffers |

The hand-overs between cores are single-producer single-consumer rings in the cluster L2. Their head and tail words
run free, so there are no locks. Each core reloads its NPU watchdog every 250 ms from the loop it waits in. A core
that hangs stops reloading, and mtk-npu then stops the AQM and starts the program again.

### Buffers

The packet SRAM holds 682 buffers of 1536 bytes and both RX cores take from the same pool. A buffer that comes free
goes to the RX core that has fewer free buffers at that moment. 128 of them are posted in the RX rings and of the rest both
directions together may queue `cap` frames, by default 400 and at most 460. At 2.2 Gbps 400 frames
are 2.2 ms, which is less than a BDP. CoDel's target and the L4S step are therefore lowered to a quarter of the
buffer time at the configured rate. With the 5 ms default the buffer limit dropped first and CoDel never acted: I
measured 6.7 % overflow drops and no CoDel drops at 1.5 Gbps.

If mtk-npu hands over two DRAM chunks (command 0x1c, `aqm_dram=1`), the pool grows to 4064 buffers of 2 KiB. The
cap then defaults to 3072 frames, which is 23 ms at 2.1 Gbps, and can go up to 3200. The cores cannot load from
DRAM, which is why the RX core copies the first 96 bytes of each frame into the packet SRAM with one HPDMA job for the
parser to read. When a scheduler marks a frame it rewrites the copy, so a 64 byte HPDMA job has to write it
back over the frame before TX. What a scheduler's lists need of a waiting frame (the next one, length, flags) is one
word per buffer in its own DTCM. The enqueue time and the port are a second word, for which its DTCM has no room, so
that one is in the packet SRAM, together with two more that only the ACK filter uses. Chunk addresses are taken only if
they are page aligned and below 4 GiB. Every core checks them again at start, so that no TDMA or HPDMA address can point
outside the chunks.

Half of the cap is promised to the two directions in the ratio of their rates, and the other half goes to whoever needs
it. At 850/50 Mbit/s and with 3072 frames the download can always queue 1451 frames and the upload 84. Without this
an upload that does not slow down (UDP above the configured rate) filled the whole pool and left 64 frames to the
download, 0.9 ms at 850 Mbit/s. On an R4 Pro that brought 8 TCP downloads from about 800 down to 443 Mbit/s.

Frames larger than 1536 bytes are dropped and counted.

### Per frame

The RX core reads about ten words of the frame. It parses Ethernet with up to two VLAN tags and then IPv4 or IPv6.
Frames with IPv6 extension headers go through as a non-IP flow. The flow is the PPE's FOE hash folded to 256 buckets.
The host is the LAN side address, so for downloads it is the destination address. For IPv6 uploads it is the source
address. IPv4 uploads already carry the WAN address after NAT, which is why for them the host is the device stamp
that the kernel writes into the PPE entry (linux-bpi #74).

The schedulers keep all their state in their own DTCM. Hosts are served round robin with a quantum of 1514 bytes,
and inside a host its flows use fq_codel's new and old lists.

There are 256 flow queues. A flow gets the one at its hash, or the first free one of the 31 behind it if that is in
use, so two flows only share a queue while 32 in a row are in use. Words 19 and 20 of a scheduler's counters are how
often a flow got another queue because frames waited in the one at its hash, and how many frames went behind others
in a shared one.

Above three quarters of the cap a flow that holds at least its share of the queue gets its head marked CE, if it is
ECN capable. This is needed because under bursts from the LAN the buffer fills and drains every few ms. CoDel's
interval of standing queue never passes in that case, and before this mark the overflow drop was the only signal. In
one 30 s upload with 8 CUBIC flows there were 5143 overflow drops and no CE mark. Marking rewrites the IP header: TOS
and checksum by RFC 1624 for IPv4, the traffic class for IPv6.

Some ISPs clear the ECN field of outgoing packets. On such a line no upload mark reaches the receiver. The sender
therefore never slows down on one, which leaves the upload queue at the cap. I measured this on an R4 Pro whose ISP
clears ECN after its first router. During 8-flow uploads its queue held about 2800 of 3072 frames, although the AQM
set 7000 to 9000 marks per second. Feature bit 32 makes the upload scheduler drop where it would mark. CoDel then
drops ECT frames, ECT(1) frames are treated as classic ones (a drop at the L4S step for every frame above 1 ms would
be far too much loss for an L4S sender) and above three quarters of the cap the flow's head is dropped instead of
marked. The next such drop in that flow waits until the frame behind the dropped one has left, the same rate as the
marks. These drops are counted with the overload signals. Download keeps marking, as its marks are set after the
ISP.

TX goes to QDMA with TPORT 5, as QDMA then queues the frame by its QID and sends it to the final port in the
descriptor. Wi-Fi (WDMA) and MTK-tagged GDM
ports get their PSE info words back from RX (command 0x1a). This is what lets offloaded Wi-Fi flows go through the
AQM as well.

When a short frame follows a long one at once, the long one can leave the TDMA with the info words of the short one. A
frame for another port therefore keeps those of the last frame that had some. A short frame with words of its own that
differ from those of the frame before, for another station for example, gets a frame of 64 bytes in front that goes
through QDMA to the drop port. It gets none behind a frame that had no words of its own.
How many there were is in the first word at 0x0983c400 after command 0x22.

The hardware fills the four RX rings in turn, and two cores empty them. The RX cores number the frames by their place in
the rings, so that the schedulers can take them by number and a flow stays in order. If the turn ever breaks, the program
goes on without the numbers until the rings have agreed with them for a while. Bit 8 of statistics word 1 shows whether
the order is kept, and the word at 0x0983c420 counts how often it was lost since the start.

### What waits in the Wi-Fi chip

The Wi-Fi chip has a long queue of its own for each station, which is about 100 ms in a full channel. The program counts
what it sends to a station, so that it can compare this with what the chip is done with. Linux counts the second one in a
page that the program reads (meehien/linux-bpi#158, needs `aqm_dram=1`). If the page has nothing useful in it all limits
are gone, as described in `sta.h`.

There are two limits, which `aqm_sta_us` sets. Both are off by default:

- Bit 20 (`aqm_sta_us=1048576`) is for a station that dozes. A station which looks for other networks leaves the channel
  for about 100 ms at a time, and the chip then drops all but about 128 of its frames. With this bit such a station gets
  at most 112 frames until it has not dozed for a second, while the rest waits in the AQM. On an R4 Pro a download during
  such a search went from 48 to between 245 and 286 Mbps.
- Bits 15:0 are a time in us, so that the scheduler sends a station only what the chip gets rid of in this time. This
  works as long as the chip does not drop frames by itself. With more UDP than the radio takes the count is wrong after
  0.75 s, which is why I leave it at 0.

### Host commands

mtk-npu sends these to the management core. The reply is 0x300 + cmd.

| cmd | argument |
|---|---|
| 0x10 | WAN PSE port |
| 0x11 / 0x12 | upload / download rate in kbps, at most 10000000 (0 = no pacing), also while running. The scheduler takes it over when it next writes its counters, word 15 of them is the rate in use |
| 0x13 / 0x14 | CoDel target / interval in us (default 5000 / 100000, the target is lowered as above) |
| 0x15 | L4S step in us (default 1000) |
| 0x16 | features: 1 ECN, 2 L4S, 4 ACK filter up, 8 ACK filter down, 16 per-host fairness, 32 drop instead of mark on upload (default 31), test: 128 a flow always takes the queue at its hash, 256 no part of the cap is promised to a direction, 512 does the same as 0x1f 1 (without it 0x1f stays as it is) |
| 0x17 | QID for a final port: port << 8 \| QID (0xff = the entry's own) |
| 0x18 | cap: frames both directions may queue |
| 0x1a / 0x1b | info ports (default 0x2302) / bits of RX word 4 handed back to them |
| 0x1c | DRAM chunk: page aligned address below 4 GiB \| index 0 or 1, address 0 removes it |
| 0x1d | frames for info ports shorter than this (bytes) get a dropped frame in front when they need one, also while running; 0 = never (default 1024) |
| 0x27 | page aligned address below 4 GiB of the page with what the Wi-Fi chip is done with, 0 removes it (reply 0x10 while running, 0x11 for a bad address) |
| 0x28 | us that downloads to one Wi-Fi station may wait in the chip, also while running; 0 = only count (default). Bits 18:16: at least so many A-MPDUs, 0 = 3. Bit 19: the last of them by the station's share of the radio. Bit 20: a limit of 112 frames for a station that dozes, as it looks for other networks (reply 0x12 above 50000, 0x13 without the page) |
| 0x1e | test: bits 15:0: final ports whose frames go there without QDMA, also while running; 0 = none (default). For the Wi-Fi ports 8 and 9 with the page: when the WDMA ring of one is full, downloads to its stations wait, and frames from the LAN to them are dropped. Bit 17: only count that. Counters: S_SC_RING in tops.c |
| 0x1f | test, with the frames in DRAM, only while stopped: 1 = the RX cores read the head of a frame where it lies, through the core's data cache, without the copy into the packet SRAM (map.S); 3 = the same, and each head is compared with a copy made right after: the words the core kept and the line as its cache still holds it (as slow as with the copy; words 116 to 119 in the DTCM of RX core 0 and 1: heads compared, heads that differed, id and word of the last one, the bits that differed; padded frames are not compared); 0 = with the copy (default). State at the last start: word 8 there (1 on, 2 not possible); an exception of such a core: words 112 to 115, cleared when a core turns the map on, and the last one that was cleared: words 108 to 111 (anything after power-on). A core that takes an exception while it turns the map on never reports running, and the start fails with 0x200 |
| 0x20 | start: TDMA set-up, a few frames of its own to find the ring that is next (reply 0x400 if one is lost), cores run, then TOPS LIVE to the host |
| 0x21 | stop: drain port 10, send what is queued, TDMA off (reply 0x4000: a core was not done in time, frames were dropped) |
| 0x22 | statistics into the management core's DTCM (words 0-127, listed in tops.c) |
| 0x23 | test: inject frames to port 10 (closed loop) |
| 0x24 | test: post one faulty TX descriptor |
| 0x25 | test: stop the heartbeat and the watchdog reload |
| 0x26 | ms (0 = for good, the default, at most 600000) for which a rate given with 0x11 or 0x12 while running holds. After that the direction goes back to its last rate that was given for good, or while stopped, a stop does the same. The same rate again starts the time anew. Counts for later 0x11 and 0x12 |

## Measured

The first test was on an R4 Pro with a 2.1 Gbps line, where the download was paced at 2.0 Gbps. Moving the frames
from the packet SRAM to DRAM brought the overflow drops of a download down from 6 % to 0.04 %. For L4S I used macOS
15 against Apple's networkQuality servers as the client, because both sides negotiate AccECN and L4S, and paced the
download at 300 Mbps. 14 % of the download frames got CE,
the average queue delay was 1.3 ms and the loss 2.4 %. With L4S off the loss was 6.0 %. These were single runs, so I
would not read more than the direction into them.

## Credits

The four RX rings with the order of the frames, the CoDel clock, the flow queues, the promised part of the pool and all of
`sta.c` are by Manuel Garcia. His patches and what he measured with each of them are on the branch `lab` of
[bpi-r4-pro-patches](https://github.com/1904cruz-cell/bpi-r4-pro-patches).

## License

GPL-2.0-only, see LICENSE.
