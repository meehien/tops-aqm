# Features

| Feature | State | Issue |
|---|---|---|
| flow queueing with CoDel per flow (RFC 8289) and ECN marking, one scheduler core per direction | done | #1 |
| L4S marking step for ECT(1) frames (RFC 9331) | done | #1 |
| per-device fairness: round robin over LAN hosts, the kernel's device stamp for IPv4 uploads | done | #1 |
| conservative ACK filter, up and down | done | #1 |
| pacing just under the line rate, token bucket with an exact long-run rate | done | #1 |
| longest-queue drop and overload CE marking near the cap | done | #1 |
| frames in two 4 MiB DRAM chunks (HPDMA head copies), packet SRAM pool without them | done | #1 |
| Wi-Fi (WDMA) and MTK-tagged GDM ports through the AQM (info ports) | done | #1 |
| watchdog reload from every core, TX self-recovery, RX drain after stop | done | #1 |
| host unit tests of aqm.c and parse.h over both buffer layouts | done | #1 |
| reproducible images (SOURCE_DATE_EPOCH in the image header) | done | #1 |
| upload drops instead of marking (feature bit 32), for ISPs that clear ECN on outgoing packets | done | #2 |
| frames below 60 bytes (a short frame whose VLAN tag the PPE took off) are padded, not dropped | done | #3 |
| a CoDel clock that does not wrap within seconds | done | #5 |
| a queue of its own for each flow while there is one (32 places from its hash on) | done | #6 |
| a Wi-Fi download keeps its info words in front of a short frame for any other port | done | #4, #7 |
| both RX cores and all four RX rings are used, the frames of a flow stay in order | done | #7 |
| half of the buffer pool is promised to the directions in the ratio of their rates | done | #7 |
| a limit of 112 frames for a Wi-Fi station that dozes (bit 20 of `aqm_sta_us`, off by default) | done | #7 |
| a time limit for each Wi-Fi station (bits 15:0 of `aqm_sta_us`, off by default) | stops working when the chip drops frames | #7 |
| a failed start or a stop with a full queue does not block the next start | done | #7 |
| a new rate while the program runs, also for a limited time (commands 0x11, 0x12 and 0x26) | done | #7 |
| frames past QDMA for some ports (command 0x1e, off by default) | experiment | #7 |
| heads of the frames read in DRAM without a copy (feature bit 512, off by default) | experiment | #7 |
