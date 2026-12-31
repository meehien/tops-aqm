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
| a Wi-Fi download keeps its info words in front of a short frame for the WAN port | done | #4 |
