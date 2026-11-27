# Ø2-02 Jetson backpack — electronics BOM (net buy list after allocation)

Compiled 2026-08-22 against `NERD\NERD PARTS INVENTORY.md`. Electronics only — the rail and the
printed backpack are separate.

**What this is for:** moving the *mind* onto the dog. Today OMEGA-ARC runs on the PC and Ø2-02
reaches it over Wi-Fi/Tailscale; with a Jetson on his back the mind rides along and the network
becomes a bonus rather than a lifeline. The body/mind split does not change — only the mind's URL
does (`O2_MIND_URL` → `localhost`). See `src/o2/mind.py`.

---

## ALREADY OWNED — do not re-buy (~$50 saved)

| Have | Qty free | Use here | Note |
|---|---|---|---|
| **XL4015 5A CC/CV buck module** | 3 free | **Dog battery → 12 V for the Jetson** | Input 8–38 V covers the 8S pack (24–33.6 V); 12 V @ ~2 A is well inside its 5 A rating. Heatsink it, give it airflow. |
| **Gikfun 40mm 3W speaker** | 2 free | His voice out of the backpack | |
| **MTDELE MOSFET switch module 15A** | 4 free | Soft power switch / kill for the Jetson rail | |
| **240pc diode kit (1N5822 Schottky)** | plenty | Reverse-polarity protection on the tap | |
| **BNTECHGO 18AWG silicone + uxcell 17AWG** | shared pool | Battery tap and 12 V run | |
| **XT30 pigtail pairs** | 6 (Duck first claim) | Battery-side connector | Buy more if Duck needs them |
| **SunFounder USB mini mic** | 1 (Duck/Pi) | Optional local mic | Borrowable, or skip — the dog has a mic array |
| **MAX98357A I2S amp** | 2 (Duck 1, B2EMO claim on spare) | *Alternative* to the USB audio path | Digital I2S straight to a speaker, one board — but both are spoken for and it needs 40-pin wiring |
| **Unitree 4D LiDAR L2 — SPARE** | 1 FREE | Perception, if you ever want a second scanner on the Jetson | The Pro already has one onboard; this is a genuine free asset |

---

## PRICED FOR REAL, 2026-08-23 — and the estimates below were badly out

Shopped it properly. Two things changed: **NAND and Jetson prices have surged**, and **the dog is
in Norway**, so the region variant and the supplier both matter.

| # | Item | Ordered as | Supplier | Real $ | Est. was |
|---|---|---|---|---|---|
| 1 | Jetson Orin Nano Super Dev Kit 8 GB | **`945-13766-0005-000`** — the **EU/UK** region SKU | Arrow | **399.00** | 249 |
| 2 | NVMe SSD | `SDAQNTW-512G-1022` SanDisk **512 GB** | Arrow | **167.69** | 60 (for 1 TB) |
| 3 | Wi-Fi 6E + antennas | **Waveshare AX210 NIC**, incl. IPEX→SMA cables and 2.4/5 G SMA antennas | Amazon.de | **30.65** | 25 |

**Arrow subtotal $566.69.** Amazon.de is EU-local, free delivery over €59.

### Buying notes that cost time to learn

- **Region variant matters.** Three otherwise-identical Jetson SKUs differ by mains adapter and
  regulatory build: `-0000-000` US/CA/CN/JP/PH, **`-0005-000` EU/UK/RS/UA/SG/VN/HK/KR/MY/IL**,
  `-0007-000` IN/TW. Norway → `-0005-000`.
- **Never Amazon for the Jetson: $549-669** there against Arrow's $399, because Amazon has no
  first-party stock and third parties mark it up.
- **Arrow cannot supply the Wi-Fi card.** Every AX210 out of stock behind **100-1000 unit
  minimums** — it is a volume distributor. Digi-Key NO and Komplett.no list none at all. A bare
  AX210 is an OEM/consumer part.
- **Buy the card WITH antennas.** Item 3's warning was right and then some: the bare card has only
  IPEX-4 sockets and cannot transmit until pigtails are fitted, and Waveshare's own IPEX antennas
  are 5G/GNSS — the wrong band entirely.
- **512 GB, not 1 TB.** At current prices 1 TB is ~$190+. JetPack is ~30 GB and a 7-12B model
  5-9 GB; SLAM maps and recorded video are the real consumers. 512 GB is the sane middle.

### Already answered, do not re-litigate

- **Pack voltage: 8S, 24-33.6 V** — stated at the top of this file. It is not an unknown, and on
  2026-08-23 I briefly treated it as one and nearly had a buck converter bought over it.
- **The buck is ALREADY OWNED** — XL4015 ×3, input 8-38 V, correct part. **Do not buy one.**
- **XT30 pigtails ALREADY OWNED** — 6 pairs.

So the genuine remaining buys beyond the three above are small: **fuse holder + blade fuses**,
**5.5 × 2.5 mm barrel pigtails**, and a **USB audio adapter** (items 4-6 below).

## BUY — core (original estimate, ~$362)

| # | Item | Why | ~$ |
|---|---|---|---|
| 1 | **Jetson Orin Nano Super Developer Kit, 8 GB** | The brain. 67 TOPS; runs a local LLM + Kokoro TTS + vision. Includes carrier, heatsink+fan, and a 19 V bench supply. | 249 |
| 2 | **NVMe M.2 2280 SSD, 1 TB** (Crucial P3 / WD SN580 class) | Boot + models. Do **not** run this from microSD — models are GBs and SD wears out. | 60 |
| 3 | **Intel AX210 M.2 E-key Wi-Fi 6E/BT card + 2 pigtail antennas** | How he joins your hotspot / Tailscale. **VERIFY your SKU first** — some Orin Nano kits ship without a wireless card, and that's the common gotcha. | 25 |
| 4 | **Inline fuse holder + blade fuse assortment (5–10 A)** | Non-negotiable when tapping a ~200 Wh pack. Fuse at the battery end of the tap. | 10 |
| 5 | **5.5 × 2.5 mm barrel pigtails (pack)** | Buck output → Jetson barrel jack. Confirm the kit's barrel size when it lands. | 8 |
| 6 | **USB audio adapter (CM108-class)** | Speaker path for the JETSON — but **check the dog's own speaker first** (2026-08-23). The Go2 `vui` client offers only volume/brightness, no playback API (the G1 gets `TtsMaker`/`PlayStream`; the Go2 does not) — but with root the speaker is an ALSA device and `aplay` should drive it. If it does, this item, item 7 and the Gikfun speaker all drop. See `sim/bridge/FIRST-CONTACT.md`. | 10 |

## BUY — optional (~$48)

| # | Item | Why | ~$ |
|---|---|---|---|
| 7 | **PAM8403 mini class-D amp** | Drives the free Gikfun 3W speaker properly from the USB dongle's line out. Skip if you use a powered USB speaker instead. | 8 |
| 8 | **30 mm blower fan** | Only if the printed backpack ends up sealed; the kit's own fan may be enough with vents. | 10 |
| 9 | **Supercap UPS / small buffer pack** | A stumble browning out the rail can corrupt the SSD mid-write. Cheap insurance, easy to add later. | 30 |

**Core total ≈ $362. With options ≈ $410.**

---

## Open questions to settle BEFORE ordering

1. **The power tap — the one real unknown.** The Go2 **EDU** documents an expansion port with power
   (and Ethernet). It is **not confirmed the Pro exposes the same thing.** Verify on the actual dog
   before committing to a wiring plan; worst case you tap the battery directly, which is exactly why
   item 4 (fuse) is mandatory. *Do not skip this check.*
2. **Wi-Fi card included?** See item 3 — confirm before buying a duplicate.
3. **Dev kit vs module+carrier.** The dev kit is the cheapest, best-documented path but is a
   ~100 × 79 mm board. A compact third-party carrier (Seeed reComputer-class) shrinks the backpack
   at the cost of money and integration time. Decide once the backpack is drawn.

## Budget & weight

- **Power:** 7–25 W depending on mode. Off the dog's pack that's roughly a **10–15 % runtime hit** —
  noticeable, not painful. Set the Jetson's power mode to cap it.
- **Weight:** the whole stack is well under 1 kg; the Go2 carries several. Not a constraint.

## Reuse note

Nothing here is Go2-specific except the battery tap. If/when the motors go to the BD-X
("kenneled, not retired"), the Jetson, SSD, Wi-Fi card, audio and buck all move with the mind —
the BD-X is getting OMEGA-ARC too. Item 6/7 (audio out) is the *same problem* as Gary's speaker,
so whatever amp+speaker combo wins there likely carries over.

---

## Decisions and logistics, 2026-08-23

**Everything converges in Norway in September.** The dog is there, Gary's bench session is there,
and the duck parts fly out on the **28 Aug** flight. That changes what needs buying:

| item | decision |
|---|---|
| Jetson EU + 512 GB SN720 | **ORDERED 2026-08-23**, Arrow, **$566.69**, shipping to **NORWAY** |
| Waveshare AX210 + antennas | Amazon.de, **$30.65**, delivers to Norway |
| Barrel pigtail 5.5 × 2.5 | GINTOOYUN DC5525, ~$13.49 — **beware the RUNCCI-YUN 5.5 × 2.1**, wrong size |
| Fuse holder | BOJACK 5 × 20 mm inline, 16 AWG, +150 fuses, ~$17.17 |
| **XT30 pigtails** | **NOT BOUGHT** — the 6 owned pairs are already on the Norway packing manifest, and the tap needs one |
| **Multizone ToF** | **VL53L8CX** chosen over the L5CX: newer, and cheaper delivered ($44.06 vs $47.74). Note it is a DIFFERENT driver from the L5CX pair the duck owns, and it is for **Gary**, not the dog |

**Fuse correction:** automotive **blade fuses are rated 32 V** and the 8S pack reaches **33.6 V** at
full charge — over the rating. Use a **5 × 20 mm glass holder rated 250 V** instead, with a **3 A**
fuse (real draw is 1.2-1.7 A).

**The dog does not need a ToF.** It already carries an L2 LiDAR and there is a **spare L2, free**,
in inventory. Any VL53 belongs on Gary, who has only sonar for depth and has had cliff detection
deferred since April. Before buying one for Gary's wall climb, **borrow the duck's in Norway and
test it** — and check the D500's minimum range first, because spinning LiDARs are typically blind
inside 10-15 cm and the climb happens at a 9.5-17 cm gap. That single number decides whether a
multizone solves a real blind spot.

**Open, and time-critical:** the Arrow order ships from the US while Bill flies on the 28th. It
either goes to the US address to travel as carry-on (it is exactly the "light, fragile, expensive
per gram" category the packing manifest already defines) or straight to Norway.

**ORDERED 2026-08-23:** the Arrow line is placed and shipping to Norway — Jetson Orin Nano Super
(EU variant) plus the 512 GB SN720. The brain is en route to where the dog is.

**Do NOT substitute a microSD for the SSD.** A 512 GB SanDisk Extreme microSD briefly looked like
a cheaper option at $116.42; it is 190 MB/s against the SN720's 3,250, wears out under SLAM and
log writes, and is not even much cheaper. This file already said it: *"Do NOT run this from
microSD — models are GBs and SD wears out."* If hunting a cheaper NVMe later, the search is
`M.2 2280 NVMe PCIe` and the trap is **M.2 SATA**, which looks identical and will not work at all
in the Jetson's PCIe-only Key-M slot.

### SSD: bought 1 TB, not 512 GB (2026-08-23)

Arrow's SSD was NOT ordered - only the Jetson. Replaced with **Intenso 1 TB M.2 2280 NVMe PCIe
Gen3 x4, $164.12** on Amazon.de: sold by Amazon, Amazon's Choice, no heatsink (the dev kit's M.2
slot is on the underside with little clearance, so PS5-style heatsinked drives are a fit risk),
and Gen3 which is exactly what the slot is - a Gen4 drive would cost more for speed the carrier
cannot use. **1 TB came in CHEAPER than Arrow's 512 GB ($167.69).**

Sized for RECORDING, not for the LiDAR. Live SLAM maps are tens of MB even with two L2s; what
fills a disk is rosbag-style session recording at ~10-60 GB/hour, and replaying measured runs is
how this project actually debugs things. Upgrading later means re-flashing JetPack and migrating,
so the headroom was worth $64.

### Bench power supply

Not needed for the Jetson - the dev kit ships its own 19 V mains adapter. Worth having to test the
**XL4015 across the pack's real range**, and if bought it must reach **at least 36 V**: the common
"0-30 V" units cannot produce the **33.6 V** of a fully charged 8S pack, which is precisely the
condition worth testing. Already owned: ALITOVE 12 V 5 A brick (fixed, bench/XM540 rail).
