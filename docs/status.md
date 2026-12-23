# Status (2026-12-23)

The goggles pair with a BETAFPV P1 AIO running fpvOS kestrel-air and link to it, and the link holds. The air unit steps
its rate up to MCS 10 (6,463 kbps), and its video shows live on the panel: the first picture within the first second, about
60 pictures/s from 3 s on. The last run of 25 s: 1,399 of 1,401 pictures complete. Runs differ: with a weak signal
(1,172 of 1,366) blocks fail at MCS 6. One start in 12 heard no air unit at all, although it was sending. Tested with one
air unit, on CH 15 (5839 MHz), on the bench.

The replies are made on the modem since 2026-12-23 ("Replies" below). The measurements in this file from before were made with
recorded ones.

How it works: [architecture.md](architecture.md).

## Running it

From the goggles: FPVOS in Select Aircraft starts the last channel; Mods > fpvOS has the channel list and pairing. BACK or
another aircraft ends it. It needs the assets below in `/data/tinkerglass/data/fpvos` and a paired air unit.

Tried on the goggles with the P1 on 2026-12-23, CH 15, next to Analog 0.7.0:

- Start from the row: video 6 to 7 s after the press. 1,202 of 1,202 pictures in one session, 1,874 of 1,874 in another.
- BACK, and the row of the aircraft DJI's UI has: DJI's firmware is back about 3 s later. BACK in the channel list closes
  only the list. ANALOG chosen during a session ends it and does not start Analog.
- `kill -9` of the child: video again after about 6 s. Of the supervisor, or of both: DJI's firmware is back after about 3 s.
- DJI's menus open over the picture, without the O4 parts, and the row has the tick.

Not tried yet:

1. Air unit off and on again while the picture shows: how long until the next one (the radio is loaded anew).
2. BACK while it waits for the air unit.
3. With an armed O4 aircraft, and with Analog on: it is refused, and Home says why.
4. Another aircraft than the one DJI's UI has: DJI asks and switches after the session ended.
5. Pair from the list: `join` was made to pair and stop, here it goes on until the link is lost. Is that enough?
6. Record: the REC sign, a file on the card, and that it is closed when the session ends.
7. Open at power-on: once after switching on, not after a restart of the UI. The row next to OPENOFDM.

On the bench:

```sh
fpvos_view join --assets=DIR --bind --live-tx --tx-gain=0x15 --fem2=01:02 --ant=1 --ul-us=3285 --seconds=20  # pair
fpvos_view join --assets=DIR        --live-tx --tx-gain=0x15 --fem2=01:02 --ant=1 --ul-us=3285 --seconds=16  # link
```

- Start the pairing run at least 8 s after the air unit's `pairing: start`.
- `--ant=1`: on the bench antennas 0 and 2 clip the converter. It is what the search for the rhythm from samples listens to; once
  the DSP runs, antennas 0 and 1 are added up. `--no-both` keeps to the one.
- The modem looks for the air unit itself, and again after a loss, once `sym0.signs` is there and unless pairing. An air unit switched
  on later is first found from samples, then the modem takes over. `--no-seek` leaves that to the ARM.
- `--ul-us=3285` puts most replies on air at about +3307 us. The real start is ~20 us later than the option says,
  because the latency constant (125740 ticks) was calibrated on leakage.
- It logs in only while the air unit broadcasts that it has no link.

The assets directory is made at run time and **never committed**. `join` needs no file in it; all tables are in the source:

| File | Content |
|---|---|
| `pair` | written by `join`: our address and the air unit's, as `ground e1e2e3e4` and `air ...`. Without it `join` makes up an address, and the air unit has to be paired again |
| `sym0.signs` | written by the receiver: the air unit's two symbols 0, so that the modem can look for it at once |

## Replies

On air with the P1, CH 15, runs of 4 to 15 s. How they are made: architecture.md, "Transmit path".

| Replies | `fpvos_view`, % of a core | Skipped replies | USB per reply |
|---|---|---|---|
| made on the ARM at 11.2 MS/s | 57 | 7..28 of ~2,600 | 74 KB |
| made on the ARM at 5.6 MS/s | not measured | 0 and 0 | 37 KB |
| symbols on the DSP, the host starts each | not measured | 10 and 10 | 672 bytes |
| loop on the AP | 23 to 25 | 0 in 24 starts of 3 s and 3 runs of 8 to 12 s | none; ~28 orders at the start |

- The login, "took us", start video, keyframes and rate requests up to MCS 6 all work. With `--both` and through four times of
  1.5 s at the lowest gain (which loses nothing here) no reply was skipped. A restart of the stream (every 65 s) costs about 5.
- Offline: all 923 connected replies of fpvDROID's `join.bin` come out with the same signs on all 3,024 tones, and three
  waveforms correlate 0.993 to 0.994 with those the P1 accepted. The DSP's symbols are 43 dB above their error.
- Not tried: an air unit first heard once the stream runs (`SAY_BURST`: the host rewrites both slots), pairing with a new address, `--mcs=3`, a session from the menu, runs of minutes.

Switch for comparison: `FPVOS_RING=0` (RXDFE banks instead of the IQ dump ring).

`join` chooses the air unit's rate by the failed blocks, and the modem steps down by itself (item 17). For the bench, `--mcs=auto:3` sets a maximum and `--mcs=3` (or
-1, 0, 5, 6, 8, 10) keeps one rate. Tried on the goggles: `--mcs=0` and `--mcs=-1`, 8 s
each; the air unit went there and stayed. Still to check there, with the video rate and signal strength in DJI's own OSD
elements:

1. `--mcs=3`. The air unit goes down on request: seen on 2026-12-23, from MCS 8 and from MCS 10 to 6.
2. Without `--mcs=`, from close to far and back: `join: rate:` lines, no hunting.

`osd-test` shows both elements without the radio: 1 Mbps, one more every ten seconds, and signal bars that fall by 5 % a second.
As the signal gets low, DJI's warning glows at the bottom edge, orange and then red. Stock again after it ends.

Recording samples: `FPVOS_JOIN_RING=FILE` keeps the last `FPVOS_JOIN_RING_N` slots (64 KB each) and writes them at the end.
With `FPVOS_JOIN_RING_BAD=10` it waits for a second in which 10 % of the blocks fail, has the DSP send samples again and
keeps the first slots from there; the DSP then goes on as before. It needs `--no-seek`: while the modem searches by itself, the
DSP is not told to go back to samples and nothing is recorded.

`FPVOS_JOIN_PROBE=MCS` (7 to 11, with `FPVOS_JOIN_RING`, `FPVOS_JOIN_RING_N=1000` and `--mcs=6`) records a rate we cannot read: after 2 s at
MCS 6 it has the DSP send samples, asks for that rate for 0.7 s and then for MCS 6 again. It turns the modem's search off. 1000 slots
are 64 MB, more than `/data` has free: let `FPVOS_JOIN_RING` be a pipe that the computer reads.

`FPVOS_GAIN_RAMP=MS` turns the receive gain down by 2 dB every MS from 9 s on, to the lowest there is, for 1 s, and prints the
correction passes a half burst at each step. `FPVOS_FALL_AT=N` sets the modem's limit for its step down in quarters of a pass a
pair (12 without it, 10 at MCS 10; at most 31). `passes=` in the status line is the last second's average a half burst.

## Things to know before changing the receiver

- **Speed.** MCS 6 needs about 2.2 ms of CPU per 1 ms slot on the A55, hence the worker threads.
- **Keyframes.** The login's keyframe requests are answered at MCS -1, and with intra refresh no other keyframe
  follows. If that one is lost, `join` asks again every 0.5 s until a picture comes. The air unit ignores a message number
  it has seen.
- **Receive gain.** Next to the air unit the stock gain compresses its bursts. The bridge sets the gain of antennas 0 and 1,
  each by itself, from the radio's own power reading of each ms (`include/fpvos_rx_gain.h`), only between two bursts and
  away from our reply. It rewrites it every 8 ms, because the stock firmware writes its own back. It must do so from the
  start: in one run the radio stood ~20 dB lower until the first write, for 12 s. Our reply must not be in the reading: with
  `--no-rx-mute` the gain stays at the stock value. Even with the mute, switching the receivers on again reads 62 dB at any
  gain, and when that fell between two looks the gain dropped by 10 dB every 2 s; a ms that touches our reply no longer
  counts. Since then, live: no change after the first 0.4 s (before: 16..24 in 13..22 s), MCS 6 at 0.75..0.77 correction passes.
- **DSP image.** The L1C must stop sending to the stock DSP before the swap, or it stops the radio within 2 ms
  (`0x232:0x24df`). The M7 compares a few words of every block and copies it itself if they differ or the DSP is late.
  A block the DSP misses arrives raw and is resampled on the ARM.
- **Phase jumps at the end of a burst.** The last 1..2 symbols of a base-rate burst can be turned by about 90 degrees
  (seen with our own transmitter coming on soon after; the cause is not proven). The fourth-power phase tracker cannot
  see quarter turns, so the pilots settle it. This was the cause of nearly all failed blocks at MCS 0 and -1.
- **Damaged pictures** keep the hardware decoder busy for ~50 ms each, and it leaves their plane sizes at zero. A
  picture dropped because of that damages the next ones: one run showed only every third picture for 13 s. So when the
  decoder falls behind, `join` empties its queue, asks for a keyframe and goes on with that (1.5 s at most).

## Measurements

| Run | Result |
|---|---|
| ring against RXDFE banks, one 14 s run each, before resampling on the DSP | bursts missed 0.1 % / 5.0 %, replies sent 98.6 % / 93.7 %, slice records intact 91 % / 86 %, pictures complete 85 % / 74 % |
| resampling on the DSP, one 34 s run | no receive overflow, 1 of 6,197 bursts missed; about half of the first 250 pictures damaged, 7 of the ~1,800 after them |
| all rates corrected, packets checked by CRC and number, three 20 s runs | pictures complete 1,103 of 1,114, 1,026 of 1,103, 1,086 of 1,141; slice records lost in the first 150 pictures 9, 79, 92 (before: 273 with error correction from MCS 3 up only, 55 with MCS 0 added and the gain held, one run each) |
| the same with the quarter turn of each base-rate symbol taken from the pilots, two 20 s runs | pictures complete 1,143 of 1,154 and 1,111 of 1,114; slice records lost in the first 150 pictures 0 and 0; failed base-rate blocks 2 of 1,236 and 0 of 1,228 |
| ARM load while linked at MCS 6, 10 s each | before the faster error correction and demapping 278 % of a core (400 % = all four), whole system 88 % busy; after 235 % and 83 %. The first run had the weaker signal, which costs more; on one recording the receiver went from 1.29 to 1.10 cores |
| FFT on the DSP, three runs of 14..20 s and one without for comparison | every burst received (2,383, 3,451, 2,374), DSP jobs avg 158 us, max 250 us, none late. Program 133 % of a core against 173 %, whole system 70 % against 74 %. Two of the three lost 7 and 8 slice records in the first 250 pictures, the third and the comparison none; every block received was right, so the cause is open |
| soft values from the DSP, two runs of 20 s and one without (an earlier build) | program 94 and 98 % of a core against 158 %, whole system 57 and 58 % against 72 %. In the last run every burst received (3,424), MCS 6 blocks failed 0 of 5,078, pictures decoded 1,087 of 1,087. DSP jobs avg 171 us, max 246 us, none late |
| the same on recordings | same video as with the equaliser on the ARM on 7 of 7, also with every burst undone and done over on the ARM (4 of 5; the fifth is weak). With noise added the two are equal but at MCS 6's limit, where the DSP's loses slightly more (36 against 42 packets) |
| error correction on the DSP, 15 s each with and without (an earlier build) | program 57.6 % of a core against 77.5 %; 28,320 code words right on the DSP, 56 on the ARM; no decoder error in either. DSP jobs avg 198 us, none late; the longest, in a run with a bad signal, 619 us |
| its demapping on the ARM, recordings with noise added | failed MCS 6 blocks 181 -> 58 of 212, 48 -> 30 of 66, 19 -> 3 of 156, 6 -> 0 of 194; without noise the same video |
| where the time goes (`simpleperf`, live, before) | error correction 23 %, demapping 17 %, USB receive thread 21 % (nearly all in the kernel), FFT 6 % |
| the DSP reads the rate, no second try on the ARM, one 15 s run and ten short ones | every block of MCS 3, 5 and 6 right (0 of 3,826 failed in the long one, 821 of 821 pictures), also in the seconds in which the rate changes. On 13 recordings the same video as with the ARM's second try |
| the base rates on the DSP too, no error correction on the ARM while linked | live 0 failed blocks after the first second in six runs: 3 held at MCS -1, 1 at MCS 0, 2 on automatic rate up to MCS 6. 794 of 794 pictures in 15 s at 54 % of a core with OSD (before: 56 %). DSP jobs at the base rates avg 187..192 us, longest 293. On 53 recordings the same as the ARM but for three weak ones: 93 failed MCS 0 blocks of 1,974 against 90; MCS -1 the same 13 of 754. Simulated, MCS -1 comes through at -3.8 dB |
| only bytes over USB, the bridge follows the bursts and times the replies; 15 s runs in turn with the build before, two each | program 40.5 and 40.4 % of a core against 54.6 and 54.2 %, without OSD. Pictures 831 of 831 in both against 820 and 825; failed MCS 6 blocks 0 of 6,586 against 0 of 6,504. The replies stay within 0.1 us of 3,285 us after the burst, before they wandered by 1.6 us. The air unit repeated 33 and 74 packets against 804 and 808, skipped more numbers (430 and 393 against 267 and 224) and sent 14 % more video in the same time. At MCS 0 0 of 1,986 blocks failed, at MCS -1 0 of 2,400. DSP jobs avg 203 us, longest 394, none late. On 53 recordings 5,501 packets against 5,495 |
| receiving at 11.2 MS/s, six 14 s runs, one of them with `--seek` | pictures 4,557 of 4,558; DSP jobs avg 168..172 us, longest 376, none late (before: 201). One run missed 299 replies ("slot not ready") in the first pass over `join.bin.s2iq`; an earlier one at 15.36 MS/s missed 155. Open; the ARM at times stalls for up to 146 ms |
| receivers of antennas 0 and 1 off during our reply, three 14 s runs each way, strong signal | correction passes per half burst 0.73 and 0.69 (first and second half) against 0.84..0.89 and 1.06..1.43 |
| `--seek`: the modem finds the air unit itself | 12 of 12 starts, after 8..16 blocks. After 12 simulated losses of 0.1..1 s found again in 4..9 ms. After 1 s the air unit has dropped the link |
| one simulated loss a run (the DSP gets other samples, replies as usual) | 1 s with `--seek`: the air unit drops the link, its login is seen 0.08 s after the signal is back and it takes us at 0.28 s; 852 of 852 pictures. 3 s with `--both --seek`: linked again after 0.26 s, one decoder error. 1 s without `--seek`: the replies go on blind and the link holds, but the rate then stayed at MCS -1 for about 5 s |
| both the default, 8 s runs | every picture complete with a known air unit (463 and 464), with an unknown one (461) and with both off (457). Air unit found from samples first (made up), then 1 s lost: linked again 0.22 s after the signal was back, twice, one decoder error each |
| `--both` on a weak signal, MCS 6 kept, both antennas' gain turned down until they are about equally weak; combined, antenna 0 and antenna 1 in turn every four bursts, 24 s | failed half bursts 0 of 1,644, 0 of 1,638 and 52 of 1,638; correction passes at the steps from strong to weak antenna 1: 0.96, 1.51, 0.96 at first, 1.22, 1.38, 1.69 in the middle, 1.43, 1.43, 4.01 at the end. With antenna 1 much worse 0 of 1,689 against 0 of 1,686. Before the two fixes below 15 % failed combined and none on antenna 0 |
| the antennas' DC offsets (found 2026-12-23) | at low gain up to ten times the noise. Weights that change within a block made them jump: they are now taken off each antenna. And our reply's end, where the receivers come back with a click, was in the mean the DSP takes off each block, one antenna or two: a step at the block's end, which spoilt a burst when it fell into its header. Those parts are left out now. What that alone wins with one antenna was not measured |
| the ring reader slept past finished blocks (found 2026-12-23, there since the ring is used) | about one start in five lost 5 to 60 % of its bursts, in steps of 6 ms and without a gap in the block numbers. It hung on how far the radio had written when the reader woke. Since the fix none of 52 |

## Open items, in order

1. One start of our DSP image in eight gave no sign of life; the bridge tries up to three times. Cause unknown.
   It counts for more now that a session starts from the menu.
2. Once in some 190 starts the bridge on the radio stopped answering after 3 blocks, about where our DSP image is started.
   The stock radio came back and the next start was fine. The ring reader could then retry without limit, which would look
   like this; it is limited now and the 31 starts since were fine, too few to tell. Cause open.
3. Losing the signal: found again by the modem, simulated losses of up to 3 s (above). Untried: the air unit really off and on
   again, and the session's other open cases above.
4. **Honest answers.** The air unit repeats packets we already have (3 a second) and never learns which one is missing.
   How a receiver says so is not known (architecture.md). To find out: record a real receiver while it loses bursts, or turn over
   one constant bit of our header at a time and count repeats. The second needs the places of those bits, which no recording shows.
   Then **soft combining**: keep a failed block's soft values by its number and add the repeat's, 3 dB for two equal copies.
5. **Combining antennas 0 and 1** (the default since 2026-12-23, `--no-both` for one). On four recordings of both antennas with noise added: 2.9 dB
   over one antenna when both are equally good (3.0 is the most there is), 1.5..2.1 dB with the bench's 2..4 dB between them.
   Live on a weak signal never worse than the better antenna, and fewer correction passes when both are alike (above). DSP jobs
   avg 268 us and at most 460 on a strong signal, 740 on a weak one (one antenna: 185 and 362), none late. Next:
   antennas 2 and 3. `sum=` in the status line is each antenna's share.
6. The start in the modem too: in work. Finding the rhythm and learning symbol 0's signs are still the ARM's, from samples
   and symbols.
7. Pairing with the replies made here, a session from the menu, and longer runs ("Replies" above). Comes first.
8. Recalibrate the TX latency on lane 2, then drop the `--ul-us` workaround. Make `--fem2=01:02` the default if confirmed.
9. Some stock RFC programs may still overlap a reply (`stock_mid`).
10. More of the modem: more correction passes for weak words while the block has time left (the limits are 20 a job, 6 a pair; about
    80 % of the DSP's time is free), and the receive correction per antenna (worth 0.05 dB at 15 dB SNR, 1.5 dB at 30 dB).
11. Try the rest of the session on the goggles (above). Channels other than CH 15. Take up a lost link without loading the
    radio anew. Send the other commands to the air unit. The OSD shows over live video.
    Five short runs with it and five without: about 61 pictures/s from 5 s to 9 s in both. Three of the five with it had a
    decoder error, none without; blocks were lost in those three runs, but whether the OSD plays a part is open. In
    another run with it the air unit dropped the link after 6 s and came back 4 s later. The INAV font is untried.
12. Find out why MCS 6 blocks failed in the weak run (peak 200..500 of 2047). Not receiver noise: that is ~1.3 counts at
    the stock gain, 40 dB below such a signal, and more gain would win 2 dB at most. No recording of such a run exists yet
    (`FPVOS_JOIN_RING_BAD` will make one); in all recordings the channel is flat over the signal's width. One likely part
    is fixed: a burst's sign hung on leakage, and noise could flip it.
13. Find out why one start heard no air unit. `join` now prints what it received.
14. **The stock USB driver on the AP gave out long packets from the host with the length of a short one right behind them**, about one
    start in eight: the first 16 bytes, then the following packets taken for the rest. Seen in a copy of a damaged order. It
    probably also swallowed the READYs of the builds before. The host now sends one transfer at a time. Orders have a checksum
    besides; the bursts for the slots, the receiver's orders and the gain have none.
15. Look at DJI's bitrate and signal bars in a session with an air unit. The bitrate went back and forth between 0.0 Mbps and
    our value, because DJI's modem service goes on reporting its own link (`HdvtManager::codecRatePush`), with zeros;
    `stock_osd.c` now drops those. The bitrate is the one next to the signal, no longer the debug display further up, and the
    signal bars show at all. With `osd-test` all of this is right, but it was not checked that DJI's zeros came during it.
    `fpvos.so` and `fpvos_view` must be of the same build, or the OSD stays away without a message.
16. A setting for the rate in the menu (`--mcs=` exists).
17. More video bitrate. The air unit's encoder takes 57 % of the link's rate (kestrel-air, `radio_tgt_bitrate()`): about 1.8 Mbps
    at MCS 6 at 5 MHz, 2.8 at MCS 8, 3.7 at MCS 10, our maximum. The wider modes (MCS 6 at 10 MHz 3.7, MCS 10 at 20 MHz 14.9) we do not
    receive.
    **MCS 8** is 16-QAM with MCS 6's interleaver and signs, rate 3/4 matrix B, 8 words, one part of 1,728 bytes. **MCS 10** is 64-QAM,
    rate 2/3 matrix A, 12 words, three parts. The DSP does both. Live on 2026-12-23 with a strong signal, 15 s at one rate, 0 of 4,956
    blocks failed each time and every picture was right:

    | | video | passes a half burst | DSP job avg / longest |
    |---|---|---|---|
    | `--mcs=8` | 2.7 to 2.9 Mbps | 2 | 268 / 476 us |
    | `--mcs=10` | 3.8 to 4.0 Mbps | 5.6 | 306 / 583 us |

    With `auto` MCS 10 is reached after 9 s. On recordings with noise added, with the DSP's arithmetic in C: MCS 8 loses 1 of 238 half
    bursts at 11.9 dB (by the pilots) and 34 at 11.4; MCS 10 none of 234 at 17.0 dB and 2 at 16.5. MCS 10 may take 24 passes a
    job for that, the others 20. The older rates give the same as before on all recordings.
    **The modem's step down** (architecture.md, "Choosing the rate"). In C, with noise from one slot on, it asks after 30 to 93 ms
    when the signal is a little too weak, before a block is lost, and after 10 to 14 ms when it is gone at once (1 to 4 lost). Live with `FPVOS_GAIN_RAMP=300` (2 dB every 300 ms), `auto`:
    with both antennas from MCS 10 to 8 and to 6, 10 of 1,598 blocks lost at MCS 10, none at the others, no picture damaged, longest
    DSP job 874 us (the bridge gives up at 1,100). With `--no-both` it went down as far as MCS 0 in one run and MCS 3 in another, each
    step taken by the air unit within 100 ms; 1 and 3 pictures had errors.
    Open: a signal that is weak because of distance, not of our gain. To look at there: hunting between two rates, and the longest DSP job.

## Bench rules

- Antennas or loads on every port. Gain codes `0x00..0x15`. Bursts at most 2 ms with an unconditional TX off.
- Stock O4 restored after every run, nothing persistent on the goggles, `/system` and `/vendor` never written.
- The air unit's SoC reached 104 C without airflow and throttles until it is below 87 C: use a fan, keep runs short.
